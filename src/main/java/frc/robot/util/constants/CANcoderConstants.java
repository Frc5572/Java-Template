package frc.robot.util.constants;

import org.frc5572.robotools.annotations.typestate.InitField;
import org.frc5572.robotools.annotations.typestate.OptionalField;
import org.frc5572.robotools.annotations.typestate.RequiredField;
import org.frc5572.robotools.annotations.typestate.TypeStateBuilder;
import org.jspecify.annotations.NullMarked;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.signals.SensorDirectionValue;

/**
 * Tunable CANcoder magnet sensor settings. Optional values default to Phoenix 6's own defaults.
 *
 * <pre>{@code
 * CANcoderConstants encoder = new CANcoderConstantsBuilder("Arm/Encoder").clockwisePositive(false)
 *     .magnetOffset(-0.106445).finish();
 * }</pre>
 */
@NullMarked
public class CANcoderConstants extends TunableConstants<CANcoderConstants> {

    /** Positive rotation is clockwise (facing the LED side of the CANcoder). */
    public boolean clockwisePositive;
    /** Offset added to the reported position, in rotations. */
    public double magnetOffset;
    /**
     * Where the absolute position wraps, in rotations. 1.0 gives [0, 1), 0.5 gives [-0.5, 0.5), and
     * 0.0 gives [-1, 0).
     */
    public double discontinuityPoint;

    /** Create new CANcoder constants. Use {@code CANcoderConstantsBuilder}. */
    @TypeStateBuilder("CANcoderConstantsBuilder")
    public CANcoderConstants(@InitField String name, @RequiredField boolean clockwisePositive,
        @OptionalField("0.0") double magnetOffset,
        @OptionalField("0.5") double discontinuityPoint) {
        super(name);
        this.clockwisePositive = clockwisePositive;
        this.magnetOffset = magnetOffset;
        this.discontinuityPoint = discontinuityPoint;

        addBoolean("clockwisePositive", () -> this.clockwisePositive,
            v -> this.clockwisePositive = v);
        addDouble("magnetOffset", () -> this.magnetOffset, v -> this.magnetOffset = v);
        addDouble("discontinuityPoint", () -> this.discontinuityPoint,
            v -> this.discontinuityPoint = v);
    }

    /** Write these settings into {@code config}. Does not touch the device. */
    public void apply(CANcoderConfiguration config) {
        apply(config.MagnetSensor);
    }

    /** Write these settings into {@code config}. Does not touch the device. */
    public void apply(MagnetSensorConfigs config) {
        config.SensorDirection = clockwisePositive ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
        config.MagnetOffset = magnetOffset;
        config.AbsoluteSensorDiscontinuityPoint = discontinuityPoint;
    }

}
