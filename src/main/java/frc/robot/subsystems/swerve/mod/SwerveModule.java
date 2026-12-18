package frc.robot.subsystems.swerve.mod;

import static edu.wpi.first.units.Units.Meters;
import org.jspecify.annotations.NullMarked;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants;
import frc.robot.subsystems.swerve.util.LatencyCompensation;
import frc.robot.util.constants.CANcoderConstants;
import frc.robot.util.constants.ChangeObserver;
import frc.robot.util.constants.PIDConstants;
import frc.robot.util.constants.TalonFXConstants;
import frc.robot.util.constants.TunableConstants;

/** Swerve Module */
@NullMarked
public class SwerveModule {

    private final String inputsName;
    private final SwerveModuleIO io;
    private final CANcoderConstants encoderConstants;
    private final SwerveModuleInputsAutoLogged inputs = new SwerveModuleInputsAutoLogged();
    private final ChangeObserver driveObserver =
        TunableConstants.observe(Constants.Swerve.driveMotor, Constants.Swerve.drivePid);
    private final ChangeObserver angleObserver =
        TunableConstants.observe(Constants.Swerve.angleMotor, Constants.Swerve.anglePid);
    private final ChangeObserver encoderObserver;

    /** Main loop period; matches the discretization in {@code Swerve.setModuleStates}. */
    private static final double LOOP_PERIOD_SECONDS = 0.02;
    /** Steer velocity filter time constant (CTRE's filter is 50 ms at its default 250 Hz). */
    private static final double STEER_VELOCITY_FILTER_SECONDS = 0.05;

    /** Wheel radians of drive encoder motion per radian of steering. */
    private final double couplingWheelPerSteer;
    private final double steerFilterAlpha =
        SwerveModuleMath.lowPassAlpha(LOOP_PERIOD_SECONDS, STEER_VELOCITY_FILTER_SECONDS);

    /* Coupling correction state, built from odometry samples (replayed from logged inputs). */
    private double couplingOffsetRad = 0.0;
    private double lastCouplingSteerRad = Double.NaN;

    /* setDesiredState state */
    private double filteredSteerVelocityRadPerSec = 0.0;
    private double lastTargetRad = Double.NaN;
    private long lastTargetTimeMicros = 0;

    private final String couplingOffsetKey;
    private final String steerFeedforwardKey;
    private final String couplingFeedforwardKey;

    /**
     * Swerve Module
     *
     * @param moduleId index into the motor constants
     * @param io IO implementation
     */
    public SwerveModule(int moduleId, SwerveModuleIO io) {
        this.inputsName = "Swerve/Module" + moduleId;
        this.io = io;
        this.encoderConstants = Constants.Swerve.modulesConstants[moduleId].encoder;
        ModuleConstants.ModuleKind kind = Constants.Swerve.modulesConstants[moduleId].kind;
        this.couplingWheelPerSteer =
            SwerveModuleMath.couplingWheelPerSteer(kind.couplingRatio, kind.driveGearRatio);
        this.couplingOffsetKey = inputsName + "/CouplingOffsetRad";
        this.steerFeedforwardKey = inputsName + "/SteerVelocityFeedforwardRadPerSec";
        this.couplingFeedforwardKey = inputsName + "/DriveCouplingFeedforwardRadPerSec";
        this.encoderObserver = TunableConstants.observe(this.encoderConstants);
    }

    /**
     * Update inputs for a Swerve Module.
     */
    public void updateInputs() {
        this.io.updateInputs(this.inputs);
        Logger.processInputs(this.inputsName, this.inputs);
    }

    /**
     * Set the desired state of the Swerve Module.
     *
     * <p>
     * Follows CTRE's {@code SwerveModuleImpl::Apply}:
     * <ol>
     * <li>optimize (turn the other way and reverse if more than 90 degrees off);</li>
     * <li>steer velocity feedforward from the change in target angle;</li>
     * <li>cosine compensation, never reversing the wheel;</li>
     * <li>coupling compensation: add the drive velocity the steering itself causes, so the
     * wheel's actual speed matches the request while the module turns.</li>
     * </ol>
     * The desired state is modified in place (optimized and cosine scaled), as before.
     *
     * @param desiredState The desired {@link SwerveModuleState} for the module
     */
    public void setDesiredState(SwerveModuleState desiredState) {
        Rotation2d currentAngle = inputs.anglePosition;
        desiredState.optimize(currentAngle);
        double targetRad = desiredState.angle.getRadians();
        desiredState.speedMetersPerSecond = SwerveModuleMath.cosineScale(
            desiredState.speedMetersPerSecond, targetRad, currentAngle.getRadians());

        // Only use the target change if the previous target is from the previous loop.
        long now = Logger.getTimestamp();
        double steerFeedforward = 0.0;
        if (!Double.isNaN(lastTargetRad)
            && now - lastTargetTimeMicros <= (long) (2e6 * LOOP_PERIOD_SECONDS)) {
            steerFeedforward = SwerveModuleMath.steerVelocityFeedforward(lastTargetRad,
                targetRad, LOOP_PERIOD_SECONDS);
        }
        lastTargetRad = targetRad;
        lastTargetTimeMicros = now;

        double couplingFeedforward = filteredSteerVelocityRadPerSec * couplingWheelPerSteer;
        this.io.runAnglePosition(desiredState.angle, steerFeedforward);
        this.io.runDriveVelocity(
            desiredState.speedMetersPerSecond / Constants.Swerve.wheelRadius.in(Meters)
                + couplingFeedforward,
            0);
        Logger.recordOutput(steerFeedforwardKey, steerFeedforward);
        Logger.recordOutput(couplingFeedforwardKey, couplingFeedforward);
    }

    /** Get the current Swerve Module State */
    public SwerveModuleState getState() {
        return new SwerveModuleState(
            inputs.driveVelocityRadPerSec * Constants.Swerve.wheelRadius.in(Meters),
            inputs.anglePosition);
    }

    /** Get the current Swerve Module Position */
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(
            inputs.drivePositionRad * Constants.Swerve.wheelRadius.in(Meters),
            inputs.anglePosition);
    }

    /** Run motor at given voltage with angle motor pointing forward */
    public void runCharacterization(double output) {
        io.runDriveOpenLoop(output);
        io.runAnglePosition(Rotation2d.kZero, 0.0);
        lastTargetRad = Double.NaN;
    }

    /** Returns the module position in radians. */
    public double getWheelRadiusCharacterizationPosition() {
        return inputs.drivePositionRad;
    }

    /** Returns the module velocity in rotations/sec (Phoenix native units). */
    public double getFFCharacterizationVelocity() {
        return Units.radiansToRotations(inputs.driveVelocityRadPerSec);
    }

    /** Set drive motor brake mode */
    public void setBrakeMode(boolean enabled) {
        this.io.setDriveBrakeMode(enabled);
    }

    /** Set angle motor brake mode */
    public void setFreeSpin(boolean enabled) {
        this.io.setAngleBrakeMode(!enabled);
    }

    /** Apply shared drive motor settings and gains */
    public void applyDriveConstants(TalonFXConstants motor, PIDConstants pid) {
        this.io.applyDriveConstants(motor, pid);
    }

    /** Apply shared angle motor settings and gains */
    public void applyAngleConstants(TalonFXConstants motor, PIDConstants pid) {
        this.io.applyAngleConstants(motor, pid);
    }

    private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[0];

    /**
     * Periodic function (doesn't update inputs).
     *
     * <p>
     * Builds this cycle's odometry positions:
     * <ol>
     * <li>extrapolates each drive and angle sample from when it was measured to its sample time
     * using the sampled velocity (see {@link LatencyCompensation});</li>
     * <li>removes the drive motion caused by steering (coupling), so the distance is how far the
     * wheel actually rolled.</li>
     * </ol>
     * The coupling correction accumulates from the first sample, so odometry distances start out
     * equal to the raw drive position.
     *
     * <p>
     * Also updates the filtered steer velocity used by {@link #setDesiredState}.
     *
     * @param sampleTimestamps when the odometry thread took each sample (FPGA seconds)
     */
    public void periodic(double[] sampleTimestamps) {
        driveObserver.ifDirty(
            () -> io.applyDriveConstants(Constants.Swerve.driveMotor, Constants.Swerve.drivePid));
        angleObserver.ifDirty(
            () -> io.applyAngleConstants(Constants.Swerve.angleMotor, Constants.Swerve.anglePid));
        encoderObserver.ifDirty(() -> io.applyEncoderConstants(encoderConstants));

        int sampleCount = inputs.odometryDrivePositionsRad.length;
        double[] angleRads = new double[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            angleRads[i] = inputs.odometryAnglePositions[i].getRadians();
        }
        double wheelRadiusMeters = Constants.Swerve.wheelRadius.in(Meters);
        odometryPositions = new SwerveModulePosition[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            double driveRad = LatencyCompensation.compensate(inputs.odometryDrivePositionsRad,
                inputs.odometryDriveVelocityRadsPerSec, inputs.odometryDriveTimestamps,
                sampleTimestamps, i);
            double angleRad = LatencyCompensation.compensate(angleRads,
                inputs.odometryAngleVelocityRadsPerSec, inputs.odometryAngleTimestamps,
                sampleTimestamps, i);
            if (!Double.isNaN(lastCouplingSteerRad)) {
                couplingOffsetRad += SwerveModuleMath.couplingDelta(lastCouplingSteerRad,
                    angleRad, couplingWheelPerSteer);
            }
            lastCouplingSteerRad = angleRad;
            odometryPositions[i] = new SwerveModulePosition(
                (driveRad - couplingOffsetRad) * wheelRadiusMeters,
                Rotation2d.fromRadians(MathUtil.angleModulus(angleRad)));
        }
        Logger.recordOutput(couplingOffsetKey, couplingOffsetRad);

        filteredSteerVelocityRadPerSec +=
            steerFilterAlpha * (inputs.angleVelocityRadPerSec - filteredSteerVelocityRadPerSec);
    }

    /** Get swerve module position at timestamp index i */
    public SwerveModulePosition getOdometryPosition(int i) {
        return odometryPositions[i];
    }

}
