package frc.robot.subsystems.swerve.gyro;

import org.jspecify.annotations.NullMarked;
import com.studica.frc.AHRS;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants;
import frc.robot.subsystems.swerve.util.PhoenixOdometryThread;
import frc.robot.subsystems.swerve.util.PhoenixOdometryThread.SampleQueue;

/** NavX2 implementation for Gyro */
@NullMarked
public class GyroNavX2 implements GyroIO {

    private AHRS gyro = new AHRS(Constants.Swerve.navXID, (int) Constants.Swerve.odometryFrequency);

    private final SampleQueue yawQueue;

    /** NavX2 implementation for Gyro */
    public GyroNavX2(PhoenixOdometryThread odometryThread) {
        this.yawQueue = odometryThread.registerSignal(() -> Units.degreesToRadians(gyro.getYaw()));
    }

    @Override
    public void updateInputs(GyroInputs inputs) {
        inputs.connected = gyro.isConnected();

        double invert = Constants.Swerve.invertGyro ? -1.0 : 1.0;

        inputs.yaw = Rotation2d.fromDegrees(invert * gyro.getYaw());
        inputs.yawVelocityRadPerSec = invert * Units.degreesToRadians(gyro.getRawGyroZ());

        inputs.pitch = Rotation2d.fromDegrees(invert * gyro.getPitch());
        inputs.pitchVelocityRadPerSec = invert * Units.degreesToRadians(gyro.getRawGyroX());

        inputs.roll = Rotation2d.fromDegrees(invert * gyro.getRoll());
        inputs.rollVelocityRadPerSec = invert * Units.degreesToRadians(gyro.getRawGyroY());

        // The NavX is read directly, so samples are stamped with the sample time and there is
        // no latency to compensate (velocity left empty).
        int n = yawQueue.size();
        double[] yawRads = new double[n];
        for (int i = 0; i < n; i++) {
            yawRads[i] = invert * yawQueue.value(i);
        }
        inputs.yawRads = yawRads;
        inputs.odometryYawTimestamps = yawQueue.copyTimestamps();
        inputs.odometryYawVelocityRadsPerSec = new double[0];
        yawQueue.clear();
    }

}
