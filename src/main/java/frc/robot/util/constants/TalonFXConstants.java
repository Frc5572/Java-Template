package frc.robot.util.constants;

import org.frc5572.robotools.annotations.typestate.InitField;
import org.frc5572.robotools.annotations.typestate.OptionalField;
import org.frc5572.robotools.annotations.typestate.RequiredField;
import org.frc5572.robotools.annotations.typestate.TypeStateBuilder;
import org.jspecify.annotations.NullMarked;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;

/**
 * Tunable general TalonFX settings: output direction, current limits, and ramps. Optional values
 * default to Phoenix 6's own defaults.
 *
 * <p>
 * Gear ratios, neutral mode, wiring-specific settings (feedback sensor source, remote sensor ID,
 * continuous wrap), and gains ({@link PIDConstants}) are left to the caller.
 *
 * <pre>{@code
 * TalonFXConstants driveMotor = new TalonFXConstantsBuilder("Swerve/DriveMotor")
 *     .clockwisePositive(true).supplyCurrentLimit(35).supplyCurrentLowerLimit(60)
 *     .supplyCurrentLowerTime(0.1).openLoopRamp(0.25).finish();
 * }</pre>
 */
@NullMarked
public class TalonFXConstants extends TunableConstants<TalonFXConstants> {

    /** Positive output spins clockwise (facing the motor shaft). */
    public boolean clockwisePositive;
    public boolean supplyCurrentLimitEnable;
    public double supplyCurrentLimit;
    public double supplyCurrentLowerLimit;
    public double supplyCurrentLowerTime;
    public boolean statorCurrentLimitEnable;
    public double statorCurrentLimit;

    /** Seconds from 0 to full output, for duty cycle and voltage open-loop control. */
    public double openLoopRamp;
    /** Seconds from 0 to full output, for duty cycle and voltage closed-loop control. */
    public double closedLoopRamp;

    /** Create new TalonFX constants. Use {@code TalonFXConstantsBuilder}. */
    @TypeStateBuilder("TalonFXConstantsBuilder")
    public TalonFXConstants(@InitField String name, @RequiredField boolean clockwisePositive,
        @OptionalField("true") boolean supplyCurrentLimitEnable,
        @OptionalField("70.0") double supplyCurrentLimit,
        @OptionalField("40.0") double supplyCurrentLowerLimit,
        @OptionalField("1.0") double supplyCurrentLowerTime,
        @OptionalField("true") boolean statorCurrentLimitEnable,
        @OptionalField("120.0") double statorCurrentLimit,
        @OptionalField("0.0") double openLoopRamp, @OptionalField("0.0") double closedLoopRamp) {
        super(name);
        this.clockwisePositive = clockwisePositive;
        this.supplyCurrentLimitEnable = supplyCurrentLimitEnable;
        this.supplyCurrentLimit = supplyCurrentLimit;
        this.supplyCurrentLowerLimit = supplyCurrentLowerLimit;
        this.supplyCurrentLowerTime = supplyCurrentLowerTime;
        this.statorCurrentLimitEnable = statorCurrentLimitEnable;
        this.statorCurrentLimit = statorCurrentLimit;
        this.openLoopRamp = openLoopRamp;
        this.closedLoopRamp = closedLoopRamp;

        addBoolean("clockwisePositive", () -> this.clockwisePositive,
            v -> this.clockwisePositive = v);
        addBoolean("supplyCurrentLimitEnable", () -> this.supplyCurrentLimitEnable,
            v -> this.supplyCurrentLimitEnable = v);
        addDouble("supplyCurrentLimit", () -> this.supplyCurrentLimit,
            v -> this.supplyCurrentLimit = v);
        addDouble("supplyCurrentLowerLimit", () -> this.supplyCurrentLowerLimit,
            v -> this.supplyCurrentLowerLimit = v);
        addDouble("supplyCurrentLowerTime", () -> this.supplyCurrentLowerTime,
            v -> this.supplyCurrentLowerTime = v);
        addBoolean("statorCurrentLimitEnable", () -> this.statorCurrentLimitEnable,
            v -> this.statorCurrentLimitEnable = v);
        addDouble("statorCurrentLimit", () -> this.statorCurrentLimit,
            v -> this.statorCurrentLimit = v);
        addDouble("openLoopRamp", () -> this.openLoopRamp, v -> this.openLoopRamp = v);
        addDouble("closedLoopRamp", () -> this.closedLoopRamp, v -> this.closedLoopRamp = v);
    }

    /**
     * Write these settings into {@code config}. Does not touch the device or any setting not listed
     * on this class.
     */
    public void apply(TalonFXConfiguration config) {
        config.MotorOutput.Inverted = clockwisePositive ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;

        config.CurrentLimits.SupplyCurrentLimitEnable = supplyCurrentLimitEnable;
        config.CurrentLimits.SupplyCurrentLimit = supplyCurrentLimit;
        config.CurrentLimits.SupplyCurrentLowerLimit = supplyCurrentLowerLimit;
        config.CurrentLimits.SupplyCurrentLowerTime = supplyCurrentLowerTime;
        config.CurrentLimits.StatorCurrentLimitEnable = statorCurrentLimitEnable;
        config.CurrentLimits.StatorCurrentLimit = statorCurrentLimit;

        config.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = openLoopRamp;
        config.OpenLoopRamps.VoltageOpenLoopRampPeriod = openLoopRamp;
        config.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = closedLoopRamp;
        config.ClosedLoopRamps.VoltageClosedLoopRampPeriod = closedLoopRamp;
    }

}
