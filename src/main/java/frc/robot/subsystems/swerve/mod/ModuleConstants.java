package frc.robot.subsystems.swerve.mod;

import org.frc5572.robotools.annotations.typestate.InitField;
import org.frc5572.robotools.annotations.typestate.RequiredField;
import org.frc5572.robotools.annotations.typestate.TypeStateBuilder;
import org.jspecify.annotations.NullMarked;
import frc.robot.util.constants.CANcoderConstants;

/** Per-module constants */
@NullMarked
public class ModuleConstants {

    /** Constants for vendor swerve modules */
    public static enum ModuleKind {
        Mk4i(5.36, 150.0 / 7.0), Mk4n(5.36, 18.75);

        public final double driveGearRatio;
        public final double angleGearRatio;

        ModuleKind(double driveGearRatio_, double angleGearRatio_) {
            driveGearRatio = driveGearRatio_;
            angleGearRatio = angleGearRatio_;
        }


    }

    public final ModuleKind kind;

    /** CAN ID for the drive motor */
    public final int driveMotorId;

    /** CAN ID for the angle motor */
    public final int angleMotorId;

    /** CAN ID for the CANCoder */
    public final int canCoderId;

    /**
     * CANcoder settings. The magnet offset is the negated reported angle (in rotations) when the
     * wheel is straight.
     */
    public final CANcoderConstants encoder;

    /** Per-module constants */
    @TypeStateBuilder("ModuleConstantsBuilder")
    public ModuleConstants(@RequiredField int driveMotorId, @RequiredField int angleMotorId,
        @RequiredField int canCoderId, @RequiredField CANcoderConstants encoder,
        @InitField ModuleKind kind) {
        this.driveMotorId = driveMotorId;
        this.angleMotorId = angleMotorId;
        this.canCoderId = canCoderId;
        this.encoder = encoder;
        this.kind = kind;
    }

}
