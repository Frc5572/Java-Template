package frc.robot.util.constants;

import org.frc5572.robotools.annotations.typestate.InitField;
import org.frc5572.robotools.annotations.typestate.OptionalField;
import org.frc5572.robotools.annotations.typestate.RequiredField;
import org.frc5572.robotools.annotations.typestate.TypeStateBuilder;
import org.jspecify.annotations.NullMarked;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.Slot2Configs;
import com.ctre.phoenix6.signals.GravityTypeValue;

/**
 * Tunable PID and feedforward gains for a Phoenix 6 closed-loop slot.
 *
 * <pre>{@code
 * PIDConstants drivePid =
 *     new PIDConstantsBuilder("Swerve/DrivePID").kP(0.0012).kS(0.251).kV(0.990).finish();
 * }</pre>
 */
@NullMarked
public class PIDConstants extends TunableConstants<PIDConstants> {

    public double kP;
    public double kI;
    public double kD;
    public double kS;
    public double kV;
    public double kA;
    public double kG;
    /** If true, kG uses {@code Arm_Cosine}; otherwise {@code Elevator_Static}. */
    public boolean isArm;

    /** Create new PID constants. Use {@code PIDConstantsBuilder}. */
    @TypeStateBuilder("PIDConstantsBuilder")
    public PIDConstants(@InitField String name, @RequiredField double kP,
        @OptionalField("0.0") double kI, @OptionalField("0.0") double kD,
        @OptionalField("0.0") double kS, @OptionalField("0.0") double kV,
        @OptionalField("0.0") double kA, @OptionalField("0.0") double kG,
        @OptionalField("false") boolean isArm) {
        super(name);
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
        this.kG = kG;
        this.isArm = isArm;

        addDouble("kP", () -> this.kP, v -> this.kP = v);
        addDouble("kI", () -> this.kI, v -> this.kI = v);
        addDouble("kD", () -> this.kD, v -> this.kD = v);
        addDouble("kS", () -> this.kS, v -> this.kS = v);
        addDouble("kV", () -> this.kV, v -> this.kV = v);
        addDouble("kA", () -> this.kA, v -> this.kA = v);
        addDouble("kG", () -> this.kG, v -> this.kG = v);
        addBoolean("isArm", () -> this.isArm, v -> this.isArm = v);
    }

    private GravityTypeValue gravityType() {
        return isArm ? GravityTypeValue.Arm_Cosine : GravityTypeValue.Elevator_Static;
    }

    /** Write these gains into {@code config}. Does not touch the device. */
    public void apply(Slot0Configs config) {
        config.kP = kP;
        config.kI = kI;
        config.kD = kD;
        config.kS = kS;
        config.kV = kV;
        config.kA = kA;
        config.kG = kG;
        config.GravityType = gravityType();
    }

    /** Write these gains into {@code config}. Does not touch the device. */
    public void apply(Slot1Configs config) {
        config.kP = kP;
        config.kI = kI;
        config.kD = kD;
        config.kS = kS;
        config.kV = kV;
        config.kA = kA;
        config.kG = kG;
        config.GravityType = gravityType();
    }

    /** Write these gains into {@code config}. Does not touch the device. */
    public void apply(Slot2Configs config) {
        config.kP = kP;
        config.kI = kI;
        config.kD = kD;
        config.kS = kS;
        config.kV = kV;
        config.kA = kA;
        config.kG = kG;
        config.GravityType = gravityType();
    }

}
