package frc.robot.subsystems.swerve.util;

import org.jspecify.annotations.NullMarked;

/**
 * Latency compensation for odometry samples, matching CTRE's swerve odometry (Phoenix 6 v26).
 *
 * <p>
 * CTRE extrapolates each position to the sample time using its velocity:
 * {@code value + velocity * min(sampleTime - signalTime, 0.3)}. The 0.3 s cap limits the
 * correction from stale data, such as after a device drops off the bus.
 *
 * <p>
 * This runs on the main loop from logged inputs, so replay re-runs it.
 */
@NullMarked
public final class LatencyCompensation {

    /** Largest latency compensated for, in seconds (CTRE uses 0.3 s). */
    public static final double MAX_LATENCY_SECONDS = 0.3;

    private LatencyCompensation() {}

    /**
     * Extrapolates {@code value} from {@code signalTime} to {@code sampleTime}.
     *
     * @param value measured value
     * @param slope rate of change of the value, per second
     * @param signalTime when the value was measured (seconds)
     * @param sampleTime time to extrapolate to (seconds)
     * @return the latency-compensated value
     */
    public static double compensate(double value, double slope, double signalTime,
        double sampleTime) {
        double age = Math.min(sampleTime - signalTime, MAX_LATENCY_SECONDS);
        return value + slope * age;
    }

    /**
     * Compensates sample {@code i} of a logged odometry signal.
     *
     * <p>
     * Falls back to the raw value when the slope or timestamp arrays are too short, such as when
     * replaying a log recorded before these inputs existed.
     *
     * @param values sampled values
     * @param slopes sampled rates of change of the values, per second
     * @param signalTimes when each value was measured (seconds)
     * @param sampleTimes when each sample was taken (seconds)
     * @param i sample index
     * @return the latency-compensated value of sample {@code i}
     */
    public static double compensate(double[] values, double[] slopes, double[] signalTimes,
        double[] sampleTimes, int i) {
        if (i >= slopes.length || i >= signalTimes.length || i >= sampleTimes.length) {
            return values[i];
        }
        return compensate(values[i], slopes[i], signalTimes[i], sampleTimes[i]);
    }
}
