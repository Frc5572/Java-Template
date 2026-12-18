package frc.robot.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants;
import frc.robot.subsystems.swerve.gyro.GyroIO;
import frc.robot.subsystems.swerve.gyro.GyroInputsAutoLogged;
import frc.robot.subsystems.swerve.mod.SwerveModule;

/**
 * Drives the simulation through the real {@link SwerveModule} code and checks that odometry from
 * the simulated sensors tracks the ground truth.
 */
class SwerveSimTest {

    private static final double LOOP = 0.02;

    @BeforeAll
    static void initHal() {
        // DCMotorSim reads the simulated battery voltage.
        assertTrue(HAL.initialize(500, 0));
    }

    private final SwerveSim sim = new SwerveSim(new Pose2d(2.0, 3.0, Rotation2d.kZero));
    private final GyroIO gyro = sim.gyroIO(null);
    private final GyroInputsAutoLogged gyroInputs = new GyroInputsAutoLogged();
    private final SwerveIO.SwerveInputs swerveInputs = new SwerveIO.SwerveInputs();
    private final SwerveModule[] modules = new SwerveModule[4];
    private final SwerveDriveOdometry odometry;
    private double now = 1.0;

    SwerveSimTest() {
        for (int i = 0; i < modules.length; i++) {
            modules[i] = new SwerveModule(i, sim.moduleIO(i, null));
        }
        SwerveModulePosition[] positions = readSensors();
        odometry = new SwerveDriveOdometry(Constants.Swerve.swerveKinematics, gyroInputs.yaw,
            positions, sim.getGroundTruthPose());
    }

    /** Reads every input and returns the latest module positions. */
    private SwerveModulePosition[] readSensors() {
        for (SwerveModule module : modules) {
            module.updateInputs();
        }
        gyro.updateInputs(gyroInputs);
        SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
        for (int i = 0; i < modules.length; i++) {
            positions[i] = modules[i].getPosition();
        }
        return positions;
    }

    /** Runs one robot loop: read sensors, update odometry, command, then step the sim. */
    private void loop(ChassisSpeeds speeds) {
        for (SwerveModule module : modules) {
            module.updateInputs();
        }
        gyro.updateInputs(gyroInputs);
        sim.updateInputs(swerveInputs);
        for (SwerveModule module : modules) {
            module.periodic(swerveInputs.timestamps);
        }
        for (int i = 0; i < swerveInputs.timestamps.length; i++) {
            SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
            for (int j = 0; j < modules.length; j++) {
                positions[j] = modules[j].getOdometryPosition(i);
            }
            odometry.update(Rotation2d.fromRadians(gyroInputs.yawRads[i]), positions);
        }

        SwerveModuleState[] states = Constants.Swerve.swerveKinematics
            .toSwerveModuleStates(ChassisSpeeds.discretize(speeds, LOOP));
        for (int i = 0; i < modules.length; i++) {
            modules[i].setDesiredState(states[i]);
        }
        now += LOOP;
        sim.update(now, true);
    }

    @Test
    void producesOneSamplePerOdometryPeriod() {
        loop(new ChassisSpeeds());
        loop(new ChassisSpeeds());
        int expected = (int) Math.round(LOOP * Constants.Swerve.odometryFrequency);
        assertEquals(expected, swerveInputs.timestamps.length);
        assertEquals(expected, gyroInputs.yawRads.length);
    }

    @Test
    void drivesSidewaysAndOdometryTracks() {
        for (int i = 0; i < 100; i++) {
            loop(new ChassisSpeeds(0.0, 2.0, 0.0));
        }
        Pose2d truth = sim.getGroundTruthPose();
        // Moved about 4 m left (less a little for acceleration), and not forward.
        assertTrue(truth.getY() - 3.0 > 3.5, "moved " + (truth.getY() - 3.0));
        assertEquals(2.0, truth.getX(), 0.1);
        assertEquals(0.0, truth.getRotation().getRadians(), 0.05);

        Pose2d est = odometry.getPoseMeters();
        assertEquals(0.0, est.getTranslation().getDistance(truth.getTranslation()), 0.05);
    }

    @Test
    void spinsAndGyroMatchesGroundTruth() {
        for (int i = 0; i < 50; i++) {
            loop(new ChassisSpeeds(1.0, 0.0, 2.0));
        }
        readSensors();
        Pose2d truth = sim.getGroundTruthPose();
        assertTrue(Math.abs(truth.getRotation().getRadians()) > 0.5);
        assertEquals(0.0, gyroInputs.yaw.minus(truth.getRotation()).getRadians(), 1e-9);

        Pose2d est = odometry.getPoseMeters();
        assertEquals(0.0, est.getTranslation().getDistance(truth.getTranslation()), 0.05);
    }

    @Test
    void disabledStops() {
        for (int i = 0; i < 25; i++) {
            loop(new ChassisSpeeds(3.0, 0.0, 0.0));
        }
        for (int i = 0; i < 50; i++) {
            now += LOOP;
            sim.update(now, false);
        }
        Pose2d before = sim.getGroundTruthPose();
        now += LOOP;
        sim.update(now, false);
        assertEquals(0.0, sim.getGroundTruthPose().getTranslation()
            .getDistance(before.getTranslation()), 1e-3);
    }
}
