package frc.tuner;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import edu.wpi.first.math.geometry.Rotation2d;

/**
 * Computes CANcoder magnet offsets that make every swerve module read zero at its current angle.
 *
 * <p>
 * Relies on the names used in {@code Constants.Swerve}: encoder groups are
 * {@code Swerve/Module<N>/Encoder}, and {@code SwerveModule} logs the absolute angle as
 * {@code Swerve/Module<N>/AngleAbsolutePosition} (AdvantageKit capitalizes
 * {@code @AutoLog} field names).
 */
public final class SwerveOffsets {

    private SwerveOffsets() {
    }

    private static final Pattern ENCODER = Pattern.compile("Swerve/Module(\\d+)/Encoder");

    /** Key of the magnet offset field in {@code CANcoderConstants}. */
    public static final String MAGNET_OFFSET = "magnetOffset";

    /** A proposed new offset for one module. */
    public record Proposal(String name, double oldOffset, double reading, double newOffset) {
    }

    /** True if {@code name} is a swerve module's encoder group. */
    public static boolean isModuleEncoder(String name) {
        return ENCODER.matcher(name).matches();
    }

    /** The AdvantageKit key for the absolute angle of the module whose encoder is {@code name}. */
    public static String absoluteAngleKey(String name) {
        Matcher m = ENCODER.matcher(name);
        if (!m.matches()) {
            throw new IllegalArgumentException(name);
        }
        return "Swerve/Module" + m.group(1) + "/AngleAbsolutePosition";
    }

    /**
     * New offset so the current reading becomes zero. The CANcoder reports raw + offset, so the new
     * offset is the old one minus the current reading, wrapped to [-0.5, 0.5) rotations.
     */
    public static double zeroedOffset(double oldOffsetRotations, double readingRotations) {
        double v = oldOffsetRotations - readingRotations;
        return v - Math.floor(v + 0.5);
    }

    /**
     * Proposals for each encoder in {@code names}.
     *
     * @param offsets current magnet offset by encoder name (null if unknown)
     * @param readings current absolute angle by encoder name (null if unknown)
     * @param problems receives one message per module that can't be zeroed
     */
    public static List<Proposal> propose(List<String> names, Function<String, Double> offsets,
        Function<String, Rotation2d> readings, List<String> problems) {
        List<Proposal> out = new ArrayList<>();
        for (String name : names) {
            Double offset = offsets.apply(name);
            Rotation2d reading = readings.apply(name);
            if (offset == null) {
                problems.add(name + ": no magnetOffset value from the robot.");
            } else if (reading == null) {
                problems.add(name + ": no " + absoluteAngleKey(name) + " value from the robot.");
            } else {
                out.add(new Proposal(name, offset, reading.getRotations(),
                    zeroedOffset(offset, reading.getRotations())));
            }
        }
        return out;
    }

}
