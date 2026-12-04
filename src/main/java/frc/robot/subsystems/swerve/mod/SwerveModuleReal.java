package frc.robot.subsystems.swerve.mod;

import java.util.concurrent.Executor;
import java.util.concurrent.Executors;
import org.jspecify.annotations.NullMarked;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants;
import frc.robot.subsystems.swerve.util.PhoenixOdometryThread;
import frc.robot.subsystems.swerve.util.PhoenixOdometryThread.SampleQueue;
import frc.robot.util.PhoenixSignals;
import frc.robot.util.constants.CANcoderConstants;
import frc.robot.util.constants.PIDConstants;
import frc.robot.util.constants.TalonFXConstants;

/** Real swerve module implementation (assumes two TalonFXs) */
@NullMarked
public class SwerveModuleReal implements SwerveModuleIO {

    // Drive Motor and Signals
    private final TalonFX driveMotor;
    private final TalonFXConfiguration driveConfig = new TalonFXConfiguration();

    private final StatusSignal<Angle> drivePosition;
    private final SampleQueue drivePositionQueue;
    private final SampleQueue driveVelocityQueue;
    private final StatusSignal<AngularVelocity> driveVelocity;
    private final StatusSignal<Voltage> driveAppliedVolts;
    private final StatusSignal<Current> driveSupplyCurrentAmps;
    private final StatusSignal<Current> driveStatorCurrentAmps;

    // Angle Motor and Signals
    private final TalonFX angleMotor;
    private final TalonFXConfiguration angleConfig = new TalonFXConfiguration();

    private final StatusSignal<Angle> anglePosition;
    private final SampleQueue anglePositionQueue;
    private final SampleQueue angleVelocityQueue;
    private final StatusSignal<AngularVelocity> angleVelocity;
    private final StatusSignal<Voltage> angleAppliedVolts;
    private final StatusSignal<Current> angleSupplyCurrentAmps;
    private final StatusSignal<Current> angleStatorCurrentAmps;

    // Absolute Encoder Signals
    private final CANcoder absoluteEncoder;
    private final CANcoderConfiguration absoluteConfig = new CANcoderConfiguration();
    private final StatusSignal<Angle> absolutePosition;

    /** Applies configs off the main loop so tuning and brake mode changes don't block it. */
    private final Executor configExecutor = Executors.newSingleThreadExecutor();

    /** Real swerve module implementation */
    public SwerveModuleReal(int index, PhoenixOdometryThread odometryThread) {
        boolean isCanivore = Constants.Swerve.isCanviore;

        CANBus loop = isCanivore ? new CANBus("*") : CANBus.roboRIO();
        driveMotor = new TalonFX(Constants.Swerve.modulesConstants[index].driveMotorId, loop);
        angleMotor = new TalonFX(Constants.Swerve.modulesConstants[index].angleMotorId, loop);
        absoluteEncoder = new CANcoder(Constants.Swerve.modulesConstants[index].canCoderId, loop);

        // Create drive motor signals
        drivePosition = driveMotor.getPosition();
        drivePositionQueue = odometryThread.registerSignal(driveMotor.getPosition().clone());
        driveVelocity = driveMotor.getVelocity();
        driveVelocityQueue = odometryThread.registerSignal(driveMotor.getVelocity().clone());
        driveAppliedVolts = driveMotor.getMotorVoltage();
        driveSupplyCurrentAmps = driveMotor.getSupplyCurrent();
        driveStatorCurrentAmps = driveMotor.getStatorCurrent();

        // Create angle motor signals
        anglePosition = angleMotor.getPosition();
        anglePositionQueue = odometryThread.registerSignal(angleMotor.getPosition().clone());
        angleVelocity = angleMotor.getVelocity();
        angleVelocityQueue = odometryThread.registerSignal(angleMotor.getVelocity().clone());
        angleAppliedVolts = angleMotor.getMotorVoltage();
        angleSupplyCurrentAmps = angleMotor.getSupplyCurrent();
        angleStatorCurrentAmps = angleMotor.getStatorCurrent();

        // Create absolute encoder signals
        absolutePosition = absoluteEncoder.getAbsolutePosition();

        configDriveMotor(index);
        configAngleMotor(index);
        configAngleEncoder(index);

        // Configure periodic frames. Velocities run at the odometry rate too: they're sampled
        // with the positions and used for latency compensation (as in CTRE's swerve).
        PhoenixSignals.tryUntilOk(5,
            () -> BaseStatusSignal.setUpdateFrequencyForAll(Constants.Swerve.odometryFrequency,
                drivePosition, driveVelocity, anglePosition, angleVelocity));
        PhoenixSignals.tryUntilOk(5,
            () -> BaseStatusSignal.setUpdateFrequencyForAll(50.0, driveAppliedVolts,
                driveSupplyCurrentAmps, driveStatorCurrentAmps, angleAppliedVolts,
                angleSupplyCurrentAmps, angleStatorCurrentAmps));
        PhoenixSignals.tryUntilOk(5, () -> ParentDevice.optimizeBusUtilizationForAll(driveMotor,
            angleMotor, absoluteEncoder));

        // Register signals for refresh
        PhoenixSignals.registerSignals(isCanivore, drivePosition, driveVelocity, driveAppliedVolts,
            driveSupplyCurrentAmps, driveStatorCurrentAmps, anglePosition, angleVelocity,
            angleAppliedVolts, angleSupplyCurrentAmps, angleStatorCurrentAmps, absolutePosition);
    }

    private void configDriveMotor(int index) {
        /* Tunable settings: invert, current limits, ramps, PID */
        Constants.Swerve.driveMotor.apply(driveConfig);
        Constants.Swerve.drivePid.apply(driveConfig.Slot0);

        /* Neutral Mode */
        driveConfig.MotorOutput.NeutralMode = Constants.Swerve.driveNeutralMode;

        /* Gear Ratio Config */
        driveConfig.Feedback.SensorToMechanismRatio =
            Constants.Swerve.modulesConstants[index].kind.driveGearRatio;

        PhoenixSignals.tryUntilOk(5, () -> driveMotor.getConfigurator().apply(driveConfig, 0.25));
        PhoenixSignals.tryUntilOk(5, () -> driveMotor.getConfigurator().setPosition(0.0, 0.25));
    }

    private void configAngleMotor(int index) {
        /* Tunable settings: invert, current limits, ramps, PID */
        Constants.Swerve.angleMotor.apply(angleConfig);
        Constants.Swerve.anglePid.apply(angleConfig.Slot0);

        /* Neutral Mode */
        angleConfig.MotorOutput.NeutralMode = Constants.Swerve.angleNeutralMode;

        /* Gear Ratio and Wrapping Config */
        angleConfig.Feedback.FeedbackRemoteSensorID = absoluteEncoder.getDeviceID();
        angleConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
        angleConfig.Feedback.SensorToMechanismRatio = 1.0;
        angleConfig.Feedback.RotorToSensorRatio =
            Constants.Swerve.modulesConstants[index].kind.angleGearRatio;
        angleConfig.ClosedLoopGeneral.ContinuousWrap = true;

        PhoenixSignals.tryUntilOk(5, () -> angleMotor.getConfigurator().apply(angleConfig));
    }

    private void configAngleEncoder(int index) {
        Constants.Swerve.modulesConstants[index].encoder.apply(absoluteConfig);

        PhoenixSignals.tryUntilOk(5,
            () -> absoluteEncoder.getConfigurator().apply(absoluteConfig, 0.25));
    }

    @Override
    public void updateInputs(SwerveModuleInputs inputs) {
        // Drive Motor inputs
        inputs.driveConnected = BaseStatusSignal.isAllGood(drivePosition, driveVelocity,
            driveAppliedVolts, driveSupplyCurrentAmps, driveStatorCurrentAmps);
        inputs.drivePositionRad = Units.rotationsToRadians(drivePosition.getValueAsDouble());
        inputs.driveVelocityRadPerSec = Units.rotationsToRadians(driveVelocity.getValueAsDouble());
        inputs.driveAppliedVolts = driveAppliedVolts.getValueAsDouble();
        inputs.driveSupplyCurrentAmps = driveSupplyCurrentAmps.getValueAsDouble();
        inputs.driveStatorCurrentAmps = driveStatorCurrentAmps.getValueAsDouble();

        // Angle Motor inputs
        inputs.angleConnected = BaseStatusSignal.isAllGood(anglePosition, angleVelocity,
            angleAppliedVolts, angleSupplyCurrentAmps, angleStatorCurrentAmps);
        inputs.anglePosition = Rotation2d.fromRotations(anglePosition.getValueAsDouble());
        inputs.angleVelocityRadPerSec = Units.rotationsToRadians(angleVelocity.getValueAsDouble());
        inputs.angleAppliedVolts = angleAppliedVolts.getValueAsDouble();
        inputs.angleSupplyCurrentAmps = angleSupplyCurrentAmps.getValueAsDouble();
        inputs.angleStatorCurrentAmps = angleStatorCurrentAmps.getValueAsDouble();

        // Encoder inputs
        inputs.absoluteAngleConnected = BaseStatusSignal.isAllGood(absolutePosition);
        inputs.angleAbsolutePosition =
            Rotation2d.fromRotations(absolutePosition.getValueAsDouble());

        // Odometry inputs
        int n = drivePositionQueue.size();
        double[] drivePositions = new double[n];
        double[] driveVelocities = new double[n];
        Rotation2d[] anglePositions = new Rotation2d[n];
        double[] angleVelocities = new double[n];
        for (int i = 0; i < n; i++) {
            drivePositions[i] = Units.rotationsToRadians(drivePositionQueue.value(i));
            driveVelocities[i] = Units.rotationsToRadians(driveVelocityQueue.value(i));
            anglePositions[i] = Rotation2d.fromRotations(anglePositionQueue.value(i));
            angleVelocities[i] = Units.rotationsToRadians(angleVelocityQueue.value(i));
        }
        inputs.odometryDrivePositionsRad = drivePositions;
        inputs.odometryDriveVelocityRadsPerSec = driveVelocities;
        inputs.odometryDriveTimestamps = drivePositionQueue.copyTimestamps();
        inputs.odometryAnglePositions = anglePositions;
        inputs.odometryAngleVelocityRadsPerSec = angleVelocities;
        inputs.odometryAngleTimestamps = anglePositionQueue.copyTimestamps();
        drivePositionQueue.clear();
        driveVelocityQueue.clear();
        anglePositionQueue.clear();
        angleVelocityQueue.clear();
    }

    private final VoltageOut driveVoltage = new VoltageOut(0.0);

    @Override
    public void runDriveOpenLoop(double output) {
        driveMotor.setControl(driveVoltage.withOutput(output));
    }

    private final VoltageOut angleVoltage = new VoltageOut(0.0);

    @Override
    public void runAngleOpenLoop(double output) {
        angleMotor.setControl(angleVoltage.withOutput(output));
    }

    private final VelocityVoltage driveVelocityVoltage = new VelocityVoltage(0.0);

    @Override
    public void runDriveVelocity(double velocityRadPerSec, double feedforward) {
        driveMotor.setControl(
            driveVelocityVoltage.withVelocity(Units.radiansToRotations(velocityRadPerSec))
                .withFeedForward(feedforward));
    }

    private final PositionVoltage anglePositionVoltage = new PositionVoltage(0.0);

    @Override
    public void runAnglePosition(Rotation2d rotation, double velocityRadPerSec) {
        angleMotor.setControl(anglePositionVoltage.withPosition(rotation.getRotations())
            .withVelocity(Units.radiansToRotations(velocityRadPerSec)));
    }

    @Override
    public void applyDriveConstants(TalonFXConstants motor, PIDConstants pid) {
        // Copy on the main loop thread, then send to the device in the background.
        synchronized (driveConfig) {
            motor.apply(driveConfig);
            pid.apply(driveConfig.Slot0);
        }
        configExecutor.execute(() -> {
            synchronized (driveConfig) {
                PhoenixSignals.tryUntilOk(5,
                    () -> driveMotor.getConfigurator().apply(driveConfig, 0.25));
            }
        });
    }

    @Override
    public void applyAngleConstants(TalonFXConstants motor, PIDConstants pid) {
        synchronized (angleConfig) {
            motor.apply(angleConfig);
            pid.apply(angleConfig.Slot0);
        }
        configExecutor.execute(() -> {
            synchronized (angleConfig) {
                PhoenixSignals.tryUntilOk(5,
                    () -> angleMotor.getConfigurator().apply(angleConfig, 0.25));
            }
        });
    }

    @Override
    public void applyEncoderConstants(CANcoderConstants encoder) {
        synchronized (absoluteConfig) {
            encoder.apply(absoluteConfig);
        }
        configExecutor.execute(() -> {
            synchronized (absoluteConfig) {
                PhoenixSignals.tryUntilOk(5,
                    () -> absoluteEncoder.getConfigurator().apply(absoluteConfig, 0.25));
            }
        });
    }

    @Override
    public void setDriveBrakeMode(boolean enabled) {
        configExecutor.execute(() -> {
            synchronized (driveConfig) {
                driveConfig.MotorOutput.NeutralMode =
                    enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast;
                PhoenixSignals.tryUntilOk(5,
                    () -> driveMotor.getConfigurator().apply(driveConfig, 0.25));
            }
        });
    }

    @Override
    public void setAngleBrakeMode(boolean enabled) {
        configExecutor.execute(() -> {
            synchronized (angleConfig) {
                angleConfig.MotorOutput.NeutralMode =
                    enabled ? NeutralModeValue.Brake : NeutralModeValue.Coast;
                PhoenixSignals.tryUntilOk(5,
                    () -> angleMotor.getConfigurator().apply(angleConfig, 0.25));
            }
        });
    }

}
