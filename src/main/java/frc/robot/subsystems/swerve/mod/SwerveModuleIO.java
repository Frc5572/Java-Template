package frc.robot.subsystems.swerve.mod;

import org.frc5572.robotools.annotations.GenerateEmptyIO;
import org.jspecify.annotations.NullMarked;
import org.littletonrobotics.junction.AutoLog;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.subsystems.swerve.util.PhoenixOdometryThread;
import frc.robot.util.constants.CANcoderConstants;
import frc.robot.util.constants.PIDConstants;
import frc.robot.util.constants.TalonFXConstants;

/** IO for swerve module */
@GenerateEmptyIO({int.class, PhoenixOdometryThread.class})
@NullMarked
public interface SwerveModuleIO {

    /** Inputs for swerve module */
    @AutoLog
    public static class SwerveModuleInputs {
        public boolean driveConnected;
        public double drivePositionRad;
        public double driveVelocityRadPerSec;
        public double driveAppliedVolts;
        public double driveSupplyCurrentAmps;
        public double driveStatorCurrentAmps;

        public boolean angleConnected;
        public Rotation2d anglePosition = Rotation2d.kZero;
        public double angleVelocityRadPerSec;
        public double angleAppliedVolts;
        public double angleSupplyCurrentAmps;
        public double angleStatorCurrentAmps;

        public boolean absoluteAngleConnected;
        public Rotation2d angleAbsolutePosition = Rotation2d.kZero;

        /* Odometry samples, one entry per odometry thread sample. Timestamps are when each signal
         * was measured (FPGA seconds); compensate to the sample time with LatencyCompensation. */
        public double[] odometryDrivePositionsRad = new double[0];
        public double[] odometryDriveVelocityRadsPerSec = new double[0];
        public double[] odometryDriveTimestamps = new double[0];
        public Rotation2d[] odometryAnglePositions = new Rotation2d[0];
        public double[] odometryAngleVelocityRadsPerSec = new double[0];
        public double[] odometryAngleTimestamps = new double[0];
    }

    /** Update inputs */
    public void updateInputs(SwerveModuleInputs inputs);

    /** Set voltage on drive motor */
    public void runDriveOpenLoop(double output);

    /** Set voltage on angle motor */
    public void runAngleOpenLoop(double output);

    /** Set velocity setpoint */
    public void runDriveVelocity(double velocityRadPerSec, double feedforward);

    /**
     * Set angle setpoint.
     *
     * @param rotation target angle
     * @param velocityRadPerSec how fast the target is moving (feeds the angle Slot0 kV)
     */
    public void runAnglePosition(Rotation2d rotation, double velocityRadPerSec);

    /** Apply motor settings and Slot0 gains to the drive motor */
    public void applyDriveConstants(TalonFXConstants motor, PIDConstants pid);

    /** Apply motor settings and Slot0 gains to the angle motor */
    public void applyAngleConstants(TalonFXConstants motor, PIDConstants pid);

    /** Apply settings to the absolute encoder */
    public void applyEncoderConstants(CANcoderConstants encoder);

    /** Set drive brake mode */
    public void setDriveBrakeMode(boolean enabled);

    /** Set angle brake mode */
    public void setAngleBrakeMode(boolean enabled);

}
