package frc.robot.subsystems.swerve.mod;

import org.jspecify.annotations.NullMarked;
import edu.wpi.first.math.MathUtil;

/**
 * Module-level corrections from CTRE's swerve ({@code SwerveModuleImpl}, Phoenix 6 v26), as pure
 * functions so they can be tested and re-run in replay.
 *
 * <p>
 * Units: angles in radians, drive in wheel radians (the drive Talon's mechanism units, since its
 * {@code SensorToMechanismRatio} is the drive gear ratio).
 */
@NullMarked
public final class SwerveModuleMath {

    private SwerveModuleMath() {}

    /**
     * Wheel radians the drive encoder reports per radian the module steers, with the wheel not
     * rolling.
     *
     * <p>
     * The drive shaft runs through the steering axis, so steering the module turns the drive
     * gearing even when the drive motor is still. CTRE's coupling ratio is drive <i>motor</i>
     * rotations per steer rotation; dividing by the drive gear ratio converts it to the wheel
     * units the drive Talon reports.
     *
     * @param couplingRatio drive motor rotations per steer rotation
     * @param driveGearRatio drive motor rotations per wheel rotation
     */
    public static double couplingWheelPerSteer(double couplingRatio, double driveGearRatio) {
        return couplingRatio / driveGearRatio;
    }

    /**
     * Change in the coupling offset when the module steers from {@code previousSteerRad} to
     * {@code steerRad}. The shortest angular difference is used, so wrapped angles are fine as
     * long as the module turns less than half a turn between samples.
     *
     * @param previousSteerRad previous steer angle
     * @param steerRad new steer angle
     * @param couplingWheelPerSteer from {@link #couplingWheelPerSteer}
     * @return wheel radians to subtract from the drive position
     */
    public static double couplingDelta(double previousSteerRad, double steerRad,
        double couplingWheelPerSteer) {
        return MathUtil.angleModulus(steerRad - previousSteerRad) * couplingWheelPerSteer;
    }

    /**
     * Cosine compensation: scales the speed by how well the module points at its target, never
     * reversing it. Matches CTRE ({@code max(0, cos(target - current))}). After optimizing, the
     * error is at most 90 degrees, so this equals WPILib's {@code cosineScale}.
     */
    public static double cosineScale(double speed, double targetRad, double currentRad) {
        return speed * Math.max(0.0, Math.cos(targetRad - currentRad));
    }

    /**
     * Steer velocity feedforward: how fast the target angle is moving, from consecutive targets.
     *
     * @param previousTargetRad last commanded steer angle
     * @param targetRad new steer angle
     * @param periodSeconds time between the two commands
     * @return steer velocity, radians per second
     */
    public static double steerVelocityFeedforward(double previousTargetRad, double targetRad,
        double periodSeconds) {
        return MathUtil.angleModulus(targetRad - previousTargetRad) / periodSeconds;
    }

    /**
     * Gain of a single-pole low-pass filter: {@code y += alpha * (x - y)}.
     *
     * <p>
     * CTRE filters the steer velocity used for coupling compensation with fixed coefficients
     * (0.0769 / 0.9231) per odometry tick, which is a 50 ms time constant at its default 250 Hz.
     * This computes the gain for a given period so the time constant stays the same at the
     * robot's loop rate.
     */
    public static double lowPassAlpha(double periodSeconds, double timeConstantSeconds) {
        return 1.0 - Math.exp(-periodSeconds / timeConstantSeconds);
    }
}
