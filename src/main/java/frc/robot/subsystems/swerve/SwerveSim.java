package frc.robot.subsystems.swerve;

import java.util.ArrayList;
import java.util.List;
import java.util.stream.IntStream;
import org.jspecify.annotations.NullMarked;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.TimedRobot;
import frc.robot.Constants;
import frc.robot.subsystems.swerve.gyro.GyroIO;
import frc.robot.subsystems.swerve.gyro.GyroSim;
import frc.robot.subsystems.swerve.mod.SwerveModuleIO;
import frc.robot.subsystems.swerve.mod.SwerveModuleSim;
import frc.robot.subsystems.swerve.util.PhoenixOdometryThread;

/**
 * Simple drivetrain simulation, and the {@link SwerveIO} for simulation.
 *
 * <p>
 * Owns the simulated modules and gyro, and the robot's ground-truth pose. The robot moves exactly
 * as its wheels say (forward kinematics of the modules' actual states): no wheel slip, no
 * collisions, no field boundary.
 *
 * <p>
 * Call {@link #update()} once per loop from {@code simulationPeriodic} (after commands have set
 * outputs). Each call runs several physics steps at {@link Constants.Swerve#odometryFrequency},
 * recording one odometry sample per step for the module, gyro, and timestamp inputs, the same
 * shape of data the real {@link PhoenixOdometryThread} produces.
 *
 * <p>
 * Pass {@link #swerveIO}, {@link #gyroIO}, and {@link #moduleIO} to {@link Swerve#create}.
 */
@NullMarked
public final class SwerveSim implements SwerveIO {

    private final SwerveModuleSim[] modules;
    private final GyroSim gyro = new GyroSim();
    private final List<Double> timestamps = new ArrayList<>();
    private Pose2d pose;

    /**
     * Simple drivetrain simulation.
     *
     * @param initialPose ground-truth pose to start at
     */
    public SwerveSim(Pose2d initialPose) {
        this.pose = initialPose;
        this.modules = IntStream.range(0, Constants.Swerve.modulesConstants.length)
            .mapToObj(SwerveModuleSim::new).toArray(SwerveModuleSim[]::new);
    }

    /** For {@link Swerve#create}: the drivetrain-level IO. */
    public SwerveIO swerveIO(PhoenixOdometryThread odometryThread) {
        return this;
    }

    /** For {@link Swerve#create}: the gyro IO, fed by the ground truth. */
    public GyroIO gyroIO(PhoenixOdometryThread odometryThread) {
        return gyro;
    }

    /** For {@link Swerve#create}: the IO for module {@code index}. */
    public SwerveModuleIO moduleIO(int index, PhoenixOdometryThread odometryThread) {
        return modules[index];
    }

    /** The robot's actual pose in the simulation. */
    public Pose2d getGroundTruthPose() {
        return pose;
    }

    /** Advances the simulation by one robot loop. */
    public void update() {
        update(RobotController.getFPGATime() / 1e6, DriverStation.isEnabled());
    }

    /**
     * Advances the simulation by one robot loop ending at {@code now}.
     *
     * @param now FPGA time at the end of the loop, seconds
     * @param enabled whether the motors are enabled
     */
    void update(double now, boolean enabled) {
        double loopPeriod = TimedRobot.kDefaultPeriod;
        int steps = Math.max(1, (int) Math.round(loopPeriod * Constants.Swerve.odometryFrequency));
        double dt = loopPeriod / steps;

        SwerveModuleState[] states = new SwerveModuleState[modules.length];
        for (int k = 0; k < steps; k++) {
            double timestamp = now - (steps - 1 - k) * dt;
            for (int i = 0; i < modules.length; i++) {
                modules[i].step(dt, enabled, timestamp);
                states[i] = modules[i].getGroundTruthState();
            }
            ChassisSpeeds speeds = Constants.Swerve.swerveKinematics.toChassisSpeeds(states);
            pose = pose.exp(new Twist2d(speeds.vxMetersPerSecond * dt,
                speeds.vyMetersPerSecond * dt, speeds.omegaRadiansPerSecond * dt));
            gyro.step(speeds.omegaRadiansPerSecond, dt, timestamp);
            timestamps.add(timestamp);
        }

        Logger.recordOutput("Sim/GroundTruthPose", pose);
    }

    @Override
    public void updateInputs(SwerveInputs inputs) {
        inputs.timestamps = timestamps.stream().mapToDouble(Double::doubleValue).toArray();
        timestamps.clear();
    }

    /** Teleports the simulated robot. The gyro keeps its reading, like a real one would. */
    @Override
    public void resetPose(Pose2d pose) {
        this.pose = pose;
    }

}
