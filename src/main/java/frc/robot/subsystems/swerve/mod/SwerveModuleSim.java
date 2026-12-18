package frc.robot.subsystems.swerve.mod;

import java.util.ArrayList;
import java.util.List;
import org.jspecify.annotations.NullMarked;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.Constants;
import frc.robot.util.constants.CANcoderConstants;
import frc.robot.util.constants.PIDConstants;
import frc.robot.util.constants.TalonFXConstants;

/**
 * Simulated swerve module: one {@link DCMotorSim} for the drive motor and one for the steer motor,
 * with a simple onboard closed loop standing in for the Talon's.
 *
 * <p>
 * The physics is stepped by {@code SwerveSim} (see {@link #step}), not by {@link #updateInputs},
 * so it can run several steps per robot loop and produce several odometry samples, like the real
 * odometry thread.
 *
 * <p>
 * Units match {@link SwerveModuleReal}: drive in wheel radians (what the drive Talon reports),
 * steer in radians, unwrapped.
 *
 * <p>
 * <b>Coupling.</b> Steering turns the drive gearing, so the drive encoder reads the wheel's roll
 * plus {@code couplingWheelPerSteer * steerAngle}. The drive {@link DCMotorSim} models the motor
 * (encoder) side; the wheel's actual roll, used for the robot's motion, has the steer motion
 * removed. This keeps {@link SwerveModule}'s coupling compensation meaningful in sim.
 *
 * <p>
 * Phoenix Slot0 gains are not used: their units and the real plant don't carry over to this
 * model, so the sim has its own gains, with an ideal feedforward computed from the motor model.
 */
@NullMarked
public final class SwerveModuleSim implements SwerveModuleIO {

    private static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60Foc(1);
    private static final DCMotor ANGLE_MOTOR = DCMotor.getKrakenX60Foc(1);

    /** Robot mass, kg. Each drive motor accelerates a quarter of it. */
    private static final double ROBOT_MASS_KG = 60.0;
    /** Steer moment of inertia, kg m^2. */
    private static final double ANGLE_MOI = 0.004;

    /** Drive velocity gain, volts per wheel rad/s of error. */
    private static final double DRIVE_KP = 0.1;
    /** Steer position gain, volts per radian of error. */
    private static final double ANGLE_KP = 10.0;

    private static final double BATTERY_VOLTS = 12.0;

    /** One odometry sample. */
    private record Sample(double drivePositionRad, double driveVelocityRadPerSec,
        double anglePositionRad, double angleVelocityRadPerSec, double timestamp) {
    }

    private final DCMotorSim driveSim;
    private final DCMotorSim angleSim;
    private final double driveGearRatio;
    private final double angleGearRatio;
    private final double couplingWheelPerSteer;
    /** Ideal feedforward, volts per mechanism rad/s. */
    private final double driveKv;
    private final double angleKv;

    private final PIDController drivePid = new PIDController(DRIVE_KP, 0.0, 0.0);
    private final PIDController anglePid = new PIDController(ANGLE_KP, 0.0, 0.0);

    private boolean driveClosedLoop = false;
    private boolean angleClosedLoop = false;
    private double driveOpenLoopVolts = 0.0;
    private double angleOpenLoopVolts = 0.0;
    private double driveSetpointRadPerSec = 0.0;
    private double driveFeedforwardVolts = 0.0;
    private double angleSetpointRad = 0.0;
    private double angleSetpointVelocityRadPerSec = 0.0;

    private double driveStatorLimitAmps;
    private double angleStatorLimitAmps;

    private double driveAppliedVolts = 0.0;
    private double angleAppliedVolts = 0.0;

    private final List<Sample> samples = new ArrayList<>();

    /**
     * Simulated swerve module.
     *
     * @param index index into {@link Constants.Swerve#modulesConstants}
     */
    public SwerveModuleSim(int index) {
        ModuleConstants.ModuleKind kind = Constants.Swerve.modulesConstants[index].kind;
        this.driveGearRatio = kind.driveGearRatio;
        this.angleGearRatio = kind.angleGearRatio;
        this.couplingWheelPerSteer =
            SwerveModuleMath.couplingWheelPerSteer(kind.couplingRatio, kind.driveGearRatio);

        double wheelRadius = Constants.Swerve.wheelRadius.in(edu.wpi.first.units.Units.Meters);
        int moduleCount = Constants.Swerve.modulesConstants.length;
        double driveMoi = ROBOT_MASS_KG * wheelRadius * wheelRadius / moduleCount;
        this.driveSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(DRIVE_MOTOR, driveMoi, driveGearRatio),
            DRIVE_MOTOR);
        this.angleSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(ANGLE_MOTOR, ANGLE_MOI, angleGearRatio),
            ANGLE_MOTOR);

        this.driveKv = driveGearRatio / DRIVE_MOTOR.KvRadPerSecPerVolt;
        this.angleKv = angleGearRatio / ANGLE_MOTOR.KvRadPerSecPerVolt;

        anglePid.enableContinuousInput(-Math.PI, Math.PI);

        applyDriveConstants(Constants.Swerve.driveMotor, Constants.Swerve.drivePid);
        applyAngleConstants(Constants.Swerve.angleMotor, Constants.Swerve.anglePid);
    }

    /**
     * Advances the physics by {@code dt} and records an odometry sample.
     *
     * @param dt step length, seconds
     * @param enabled whether the robot is enabled; when disabled the motors are neutral, as on the
     *        real Talons
     * @param timestamp FPGA time of the sample, seconds
     */
    public void step(double dt, boolean enabled, double timestamp) {
        double driveVelocity = driveSim.getAngularVelocityRadPerSec();
        double anglePosition = angleSim.getAngularPositionRad();
        double angleVelocity = angleSim.getAngularVelocityRadPerSec();

        double driveVolts;
        double angleVolts;
        if (!enabled) {
            driveVolts = 0.0;
            angleVolts = 0.0;
            drivePid.reset();
            anglePid.reset();
        } else {
            driveVolts = driveClosedLoop
                ? driveKv * driveSetpointRadPerSec + driveFeedforwardVolts
                    + drivePid.calculate(driveVelocity, driveSetpointRadPerSec)
                : driveOpenLoopVolts;
            angleVolts = angleClosedLoop
                ? angleKv * angleSetpointVelocityRadPerSec
                    + anglePid.calculate(anglePosition, angleSetpointRad)
                : angleOpenLoopVolts;
        }

        driveAppliedVolts = limitStatorCurrent(DRIVE_MOTOR,
            MathUtil.clamp(driveVolts, -BATTERY_VOLTS, BATTERY_VOLTS),
            driveVelocity * driveGearRatio, driveStatorLimitAmps);
        angleAppliedVolts = limitStatorCurrent(ANGLE_MOTOR,
            MathUtil.clamp(angleVolts, -BATTERY_VOLTS, BATTERY_VOLTS),
            angleVelocity * angleGearRatio, angleStatorLimitAmps);

        driveSim.setInputVoltage(driveAppliedVolts);
        angleSim.setInputVoltage(angleAppliedVolts);
        driveSim.update(dt);
        angleSim.update(dt);

        samples.add(new Sample(driveSim.getAngularPositionRad(),
            driveSim.getAngularVelocityRadPerSec(), angleSim.getAngularPositionRad(),
            angleSim.getAngularVelocityRadPerSec(), timestamp));
    }

    /**
     * The module's actual state: wheel ground speed (with the steer coupling removed) and steer
     * angle. This is what moves the robot.
     */
    public SwerveModuleState getGroundTruthState() {
        double wheelVelocity = driveSim.getAngularVelocityRadPerSec()
            - couplingWheelPerSteer * angleSim.getAngularVelocityRadPerSec();
        return new SwerveModuleState(
            wheelVelocity * Constants.Swerve.wheelRadius.in(edu.wpi.first.units.Units.Meters),
            Rotation2d.fromRadians(angleSim.getAngularPositionRad()));
    }

    /**
     * Lowers the voltage so the motor's stator current stays within {@code limitAmps}.
     *
     * @param motorSpeedRadPerSec rotor speed
     */
    private static double limitStatorCurrent(DCMotor motor, double volts,
        double motorSpeedRadPerSec, double limitAmps) {
        double current = motor.getCurrent(motorSpeedRadPerSec, volts);
        if (Math.abs(current) <= limitAmps) {
            return volts;
        }
        double limitedTorque = motor.getTorque(Math.copySign(limitAmps, current));
        return motor.getVoltage(limitedTorque, motorSpeedRadPerSec);
    }

    @Override
    public void updateInputs(SwerveModuleInputs inputs) {
        inputs.driveConnected = true;
        inputs.drivePositionRad = driveSim.getAngularPositionRad();
        inputs.driveVelocityRadPerSec = driveSim.getAngularVelocityRadPerSec();
        inputs.driveAppliedVolts = driveAppliedVolts;
        inputs.driveStatorCurrentAmps = Math.abs(driveSim.getCurrentDrawAmps());
        inputs.driveSupplyCurrentAmps =
            inputs.driveStatorCurrentAmps * Math.abs(driveAppliedVolts) / BATTERY_VOLTS;

        inputs.angleConnected = true;
        inputs.anglePosition = Rotation2d.fromRadians(angleSim.getAngularPositionRad());
        inputs.angleVelocityRadPerSec = angleSim.getAngularVelocityRadPerSec();
        inputs.angleAppliedVolts = angleAppliedVolts;
        inputs.angleStatorCurrentAmps = Math.abs(angleSim.getCurrentDrawAmps());
        inputs.angleSupplyCurrentAmps =
            inputs.angleStatorCurrentAmps * Math.abs(angleAppliedVolts) / BATTERY_VOLTS;

        inputs.absoluteAngleConnected = true;
        inputs.angleAbsolutePosition =
            Rotation2d.fromRadians(MathUtil.angleModulus(angleSim.getAngularPositionRad()));

        int n = samples.size();
        inputs.odometryDrivePositionsRad = new double[n];
        inputs.odometryDriveVelocityRadsPerSec = new double[n];
        inputs.odometryDriveTimestamps = new double[n];
        inputs.odometryAnglePositions = new Rotation2d[n];
        inputs.odometryAngleVelocityRadsPerSec = new double[n];
        inputs.odometryAngleTimestamps = new double[n];
        for (int i = 0; i < n; i++) {
            Sample s = samples.get(i);
            inputs.odometryDrivePositionsRad[i] = s.drivePositionRad();
            inputs.odometryDriveVelocityRadsPerSec[i] = s.driveVelocityRadPerSec();
            inputs.odometryDriveTimestamps[i] = s.timestamp();
            inputs.odometryAnglePositions[i] = Rotation2d.fromRadians(s.anglePositionRad());
            inputs.odometryAngleVelocityRadsPerSec[i] = s.angleVelocityRadPerSec();
            inputs.odometryAngleTimestamps[i] = s.timestamp();
        }
        samples.clear();
    }

    @Override
    public void runDriveOpenLoop(double output) {
        driveClosedLoop = false;
        driveOpenLoopVolts = output;
    }

    @Override
    public void runAngleOpenLoop(double output) {
        angleClosedLoop = false;
        angleOpenLoopVolts = output;
    }

    @Override
    public void runDriveVelocity(double velocityRadPerSec, double feedforward) {
        driveClosedLoop = true;
        driveSetpointRadPerSec = velocityRadPerSec;
        driveFeedforwardVolts = feedforward;
    }

    @Override
    public void runAnglePosition(Rotation2d rotation, double velocityRadPerSec) {
        angleClosedLoop = true;
        angleSetpointRad = rotation.getRadians();
        angleSetpointVelocityRadPerSec = velocityRadPerSec;
    }

    @Override
    public void applyDriveConstants(TalonFXConstants motor, PIDConstants pid) {
        driveStatorLimitAmps =
            motor.statorCurrentLimitEnable ? motor.statorCurrentLimit : Double.POSITIVE_INFINITY;
    }

    @Override
    public void applyAngleConstants(TalonFXConstants motor, PIDConstants pid) {
        angleStatorLimitAmps =
            motor.statorCurrentLimitEnable ? motor.statorCurrentLimit : Double.POSITIVE_INFINITY;
    }

    @Override
    public void applyEncoderConstants(CANcoderConstants encoder) {}

    @Override
    public void setDriveBrakeMode(boolean enabled) {}

    @Override
    public void setAngleBrakeMode(boolean enabled) {}

}
