package frc.robot.subsystems.swerve.gyro;

import org.jspecify.annotations.NullMarked;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.Constants;
import frc.robot.subsystems.swerve.util.PhoenixOdometryThread;
import frc.robot.subsystems.swerve.util.PhoenixOdometryThread.SampleQueue;
import frc.robot.util.PhoenixSignals;

/** Pigeon2 implementation for Gyro */
@NullMarked
public class GyroPigeon2 implements GyroIO {

    private Pigeon2 gyro = new Pigeon2(Constants.Swerve.pigeonID,
        new CANBus(Constants.Swerve.isCanviore ? "*" : "rio"));

    private final SampleQueue yawQueue;
    private final SampleQueue yawRateQueue;
    private final StatusSignal<Angle> gyroYaw = gyro.getYaw();
    private final StatusSignal<AngularVelocity> yawVelocity = gyro.getAngularVelocityZDevice();
    private final StatusSignal<Angle> gyroPitch = gyro.getPitch();
    private final StatusSignal<AngularVelocity> pitchVelocity = gyro.getAngularVelocityXDevice();
    private final StatusSignal<Angle> gyroRoll = gyro.getRoll();
    private final StatusSignal<AngularVelocity> rollVelocity = gyro.getAngularVelocityYDevice();

    /** Pigeon2 implementation for Gyro */
    public GyroPigeon2(PhoenixOdometryThread odometryThread) {
        PhoenixSignals.registerSignals(Constants.Swerve.isCanviore, gyroYaw,
            yawVelocity, gyroPitch, pitchVelocity, gyroRoll,
            rollVelocity);

        // Yaw and its world-frame rate (the yaw derivative, used by CTRE for latency
        // compensation) are sampled together on the odometry thread.
        StatusSignal<Angle> odometryYaw = gyroYaw.clone();
        StatusSignal<AngularVelocity> odometryYawRate = gyro.getAngularVelocityZWorld().clone();
        PhoenixSignals.tryUntilOk(5, () -> BaseStatusSignal.setUpdateFrequencyForAll(
            Constants.Swerve.odometryFrequency, odometryYaw, odometryYawRate));
        this.yawQueue = odometryThread.registerSignal(odometryYaw);
        this.yawRateQueue = odometryThread.registerSignal(odometryYawRate);
    }

    @Override
    public void updateInputs(GyroInputs inputs) {
        inputs.connected = gyro.isConnected();

        double invert = Constants.Swerve.invertGyro ? -1.0 : 1.0;

        inputs.yaw = Rotation2d
            .fromRotations(invert * gyroYaw.getValue().in(edu.wpi.first.units.Units.Rotations));
        inputs.yawVelocityRadPerSec =
            invert * yawVelocity.getValue().in(edu.wpi.first.units.Units.RadiansPerSecond);
        inputs.pitch = Rotation2d
            .fromRotations(invert * gyroPitch.getValue().in(edu.wpi.first.units.Units.Rotations));
        inputs.pitchVelocityRadPerSec =
            invert * pitchVelocity.getValue().in(edu.wpi.first.units.Units.RadiansPerSecond);
        inputs.roll = Rotation2d
            .fromRotations(invert * gyroRoll.getValue().in(edu.wpi.first.units.Units.Rotations));
        inputs.rollVelocityRadPerSec =
            invert * rollVelocity.getValue().in(edu.wpi.first.units.Units.RadiansPerSecond);

        // Odometry samples (Pigeon reports degrees and degrees per second)
        int n = yawQueue.size();
        double[] yawRads = new double[n];
        double[] yawRates = new double[n];
        for (int i = 0; i < n; i++) {
            yawRads[i] = Math.toRadians(invert * yawQueue.value(i));
            yawRates[i] = Math.toRadians(invert * yawRateQueue.value(i));
        }
        inputs.yawRads = yawRads;
        inputs.odometryYawVelocityRadsPerSec = yawRates;
        inputs.odometryYawTimestamps = yawQueue.copyTimestamps();
        yawQueue.clear();
        yawRateQueue.clear();
    }

}
