package frc.robot.subsystems.swerve.gyro;

import java.util.ArrayList;
import java.util.List;
import org.jspecify.annotations.NullMarked;
import edu.wpi.first.math.geometry.Rotation2d;

/**
 * Simulated gyro, driven by the simulated drivetrain's ground-truth yaw rate.
 *
 * <p>
 * The yaw is integrated from the yaw rate, so like a real gyro it starts at zero and is unaffected
 * by teleporting the simulated robot. It is continuous (not wrapped), counter-clockwise positive.
 * Pitch and roll are always zero.
 */
@NullMarked
public final class GyroSim implements GyroIO {

    private record Sample(double yawRad, double yawVelocityRadPerSec, double timestamp) {
    }

    private double yawRad = 0.0;
    private double yawVelocityRadPerSec = 0.0;
    private final List<Sample> samples = new ArrayList<>();

    /**
     * Advances the gyro by {@code dt} and records an odometry sample.
     *
     * @param yawVelocityRadPerSec ground-truth yaw rate
     * @param dt step length, seconds
     * @param timestamp FPGA time of the sample, seconds
     */
    public void step(double yawVelocityRadPerSec, double dt, double timestamp) {
        this.yawVelocityRadPerSec = yawVelocityRadPerSec;
        this.yawRad += yawVelocityRadPerSec * dt;
        samples.add(new Sample(yawRad, yawVelocityRadPerSec, timestamp));
    }

    @Override
    public void updateInputs(GyroInputs inputs) {
        inputs.connected = true;
        inputs.yaw = Rotation2d.fromRadians(yawRad);
        inputs.yawVelocityRadPerSec = yawVelocityRadPerSec;
        inputs.pitch = Rotation2d.kZero;
        inputs.pitchVelocityRadPerSec = 0.0;
        inputs.roll = Rotation2d.kZero;
        inputs.rollVelocityRadPerSec = 0.0;

        int n = samples.size();
        inputs.yawRads = new double[n];
        inputs.odometryYawVelocityRadsPerSec = new double[n];
        inputs.odometryYawTimestamps = new double[n];
        for (int i = 0; i < n; i++) {
            Sample s = samples.get(i);
            inputs.yawRads[i] = s.yawRad();
            inputs.odometryYawVelocityRadsPerSec[i] = s.yawVelocityRadPerSec();
            inputs.odometryYawTimestamps[i] = s.timestamp();
        }
        samples.clear();
    }

}
