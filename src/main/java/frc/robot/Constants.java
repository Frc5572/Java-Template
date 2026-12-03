package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.studica.frc.AHRS.NavXComType;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Distance;
import frc.robot.subsystems.swerve.mod.ModuleConstants;
import frc.robot.subsystems.swerve.mod.ModuleConstants.ModuleKind;
import frc.robot.subsystems.swerve.mod.ModuleConstantsBuilder;
import frc.robot.subsystems.vision.CameraConstants;
import frc.robot.subsystems.vision.CameraConstantsBuilder;
import frc.robot.util.constants.CANcoderConstantsBuilder;
import frc.robot.util.constants.PIDConstants;
import frc.robot.util.constants.PIDConstantsBuilder;
import frc.robot.util.constants.TalonFXConstants;
import frc.robot.util.constants.TalonFXConstantsBuilder;

/**
 * Constants file.
 */
public final class Constants {

    /**
     * If true, {@link frc.robot.util.constants.TunableConstants} are published to NetworkTables and
     * can be edited live. If false, they keep their code values.
     */
    public static final boolean tunable = true;

    /** Constants for driver controls */
    public static class DriverControls {
        /** Driverstation controller Index */
        public static final int controllerId = 0;
        /** Stick axis controls less than this amount are treated as 0. */
        public static final double stickDeadband = 0.1;

        /** Maximum Translational speed (in m/s) */
        public static final double driverTranslationalMaxSpeed = 4.0;
        /** Maximum Rotational speed (in rad/s) */
        public static final double driverRotationalMaxSpeed = 4.0;
    }

    /**
     * MoveToPos constants.
     */
    public static class SwerveTransformPID {
        public static final double translationP = 2.5;
        public static final double translationI = 0.0;
        public static final double translationD = 0.0;
        public static final double rotationP = 2.0;
        public static final double rotationI = 0.0;
        public static final double rotationD = 0.0;

        public static final double maxAngularVelocity = 6.0;
        public static final double maxAngularAcceleration = 9 * 5;
    }

    /**
     * Swerve Constants
     */
    public static final class Swerve {
        /** If true, motors and absolute encoders are on canivore loop. Otherwise on rio. */
        public static final boolean isCanviore = true;

        public static final NavXComType navXID = NavXComType.kMXP_SPI;
        public static final int pigeonID = 23;
        public static final boolean invertGyro = true;

        /* Drivetrain Constants */
        public static final double trackWidth = Units.inchesToMeters(21.8);
        public static final double wheelBase = Units.inchesToMeters(21.8);
        public static final Distance wheelRadius = Inches.of(1.906);
        public static final Distance wheelDiameter = wheelRadius.times(2);
        public static final Distance wheelCircumference = wheelDiameter.times(Math.PI);

        public static final Distance bumperFront = Inches.of(17.5);
        public static final Distance bumperRight = Inches.of(17.5);

        public static final Translation2d[] swerveTranslations =
            new Translation2d[] {new Translation2d(wheelBase / 2.0, trackWidth / 2.0),
                new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),
                new Translation2d(-wheelBase / 2.0, trackWidth / 2.0),
                new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0)};

        /*
         * Swerve Kinematics No need to ever change this unless you are not doing a traditional
         * rectangular/square 4 module swerve
         */
        public static final SwerveDriveKinematics swerveKinematics =
            new SwerveDriveKinematics(swerveTranslations);

        /* Module Gear Ratios */
        public static final double driveGearRatio = (8.14 / 1.0); // MK4i L1
        public static final double angleGearRatio = ((150.0 / 7.0) / 1.0); // (150 / 7) : 1

        /* Drive Motor (shared by all modules) */
        // @formatter:off
        public static final TalonFXConstants driveMotor =
            new TalonFXConstantsBuilder("Swerve/DriveMotor")
                .clockwisePositive(true)
                .supplyCurrentLimit(35.0)
                .supplyCurrentLowerLimit(60.0)
                .supplyCurrentLowerTime(0.1)
                .openLoopRamp(0.25)
                .closedLoopRamp(0.0)
                .finish();
        // @formatter:on

        /* Drive Motor PID and SysId Characterization Values */
        // @formatter:off
        public static final PIDConstants drivePid =
            new PIDConstantsBuilder("Swerve/DrivePID")
                .kP(0.0012)
                .kS(0.251)
                .kV(0.990)
                .finish();
        // @formatter:on

        /* Angle Motor (shared by all modules) */
        // @formatter:off
        public static final TalonFXConstants angleMotor =
            new TalonFXConstantsBuilder("Swerve/AngleMotor")
                .clockwisePositive(true)
                .supplyCurrentLimit(25.0)
                .supplyCurrentLowerLimit(40.0)
                .supplyCurrentLowerTime(0.1)
                .finish();
        // @formatter:on

        /* Angle Motor PID Values */
        // @formatter:off
        public static final PIDConstants anglePid =
            new PIDConstantsBuilder("Swerve/AnglePID")
                .kP(100.0)
                .finish();
        // @formatter:on

        /* Swerve Profiling Values */
        /** Meters per Second */
        public static final double maxSpeed = 7.0;
        public static final double autoMaxSpeed = 3.0;
        /** Radians per Second */
        public static final double maxAngularVelocity = 4.0;

        /* Neutral Modes */
        public static final NeutralModeValue angleNeutralMode = NeutralModeValue.Coast;
        public static final NeutralModeValue driveNeutralMode = NeutralModeValue.Brake;

        public static final double odometryFrequency = 100.0;

        /* Teleop limits */
        public static final double forwardLimit = 10.0;
        public static final double forwardTiltLimit = 1000.0;
        public static final double leftTiltLimit = 1000.0;
        public static final double rightTiltLimit = 1000.0;
        public static final double backTiltLimit = 1000.0;
        public static final double skidLimit = 1000.0;

        /* Module Specific Constants */

        // @anchor:moduleConstants
        // @formatter:off
        public static final ModuleConstants[] modulesConstants = new ModuleConstants[] {
            // Front Left Module
            new ModuleConstantsBuilder(ModuleKind.Mk4i)
                .driveMotorId(1)
                .angleMotorId(0)
                .canCoderId(1)
                .encoder(new CANcoderConstantsBuilder("Swerve/Module0/Encoder")
                    .clockwisePositive(false)
                    .magnetOffset(-0.106445)
                    .finish())
                .finish(),
            // Front Right Module
            new ModuleConstantsBuilder(ModuleKind.Mk4i)
                .driveMotorId(7)
                .angleMotorId(6)
                .canCoderId(2)
                .encoder(new CANcoderConstantsBuilder("Swerve/Module1/Encoder")
                    .clockwisePositive(false)
                    .magnetOffset(-0.409668)
                    .finish())
                .finish(),
            // Back Left Module
            new ModuleConstantsBuilder(ModuleKind.Mk4n)
                .driveMotorId(2)
                .angleMotorId(3)
                .canCoderId(3)
                .encoder(new CANcoderConstantsBuilder("Swerve/Module2/Encoder")
                    .clockwisePositive(false)
                    .magnetOffset(-0.474121)
                    .finish())
                .finish(),
            // Back Right Module
            new ModuleConstantsBuilder(ModuleKind.Mk4n)
                .driveMotorId(5)
                .angleMotorId(4)
                .canCoderId(4)
                .encoder(new CANcoderConstantsBuilder("Swerve/Module3/Encoder")
                    .clockwisePositive(false)
                    .magnetOffset(0.402344)
                    .finish())
                .finish(),
        };
        // @formatter:on
    }

    /** Vision Constants */
    public static final class Vision {
        public static final AprilTagFieldLayout fieldLayout =
            AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeAndyMark);

        public static final Pose3d turretCenter =
            new Pose3d(new Translation3d(-0.155575, -0.13335, 0), Rotation3d.kZero);

        public static final Pose3d turretRight = new Pose3d(-0.18097, -0.27012, 0.51406,
            new Rotation3d(0, Units.degreesToRadians(-22.115), 0.0))
                .rotateAround(turretCenter.getTranslation(), new Rotation3d(Rotation2d.kZero));

        // @formatter:off
        public static final CameraConstants[] cameraConstants = new CameraConstants[] {
            new CameraConstantsBuilder()
                .name("turret")
                .height(800)
                .width(1280)
                .horizontalFieldOfView(80)
                .simFps(20)
                .simLatency(0.8)
                .latencyStdDev(0.02)
                .calibrationErrorMean(0.8)
                .calibrationErrorStdDev(0.08)
                .robotToCamera(new Transform3d(new Pose3d(), turretRight))
                .translationError(Units.inchesToMeters(6))
                .rotationError(0.3)
                .singleTagError(0)
                .finish(),
            new CameraConstantsBuilder()
                .name("back")
                .height(800)
                .width(1280)
                .horizontalFieldOfView(80)
                .simFps(20)
                .simLatency(0.3)
                .latencyStdDev(0.02)
                .calibrationErrorMean(0.8)
                .calibrationErrorStdDev(0.08)
                .robotToCamera(
                    new Transform3d(
                        -0.335,
                        0.19,
                        0.202,
                        new Rotation3d(
                            Degrees.of(180.0),
                            Degrees.of(-26),
                            Degrees.of(163))))
                .translationError(0.3)
                .rotationError(0.3)
                .singleTagError(0)
                // .findConstants(true)
                .finish(),
        };
        // @formatter:on
    }
}
