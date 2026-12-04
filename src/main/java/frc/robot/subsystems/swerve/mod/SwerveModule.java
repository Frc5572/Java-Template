package frc.robot.subsystems.swerve.mod;

import static edu.wpi.first.units.Units.Meters;
import org.jspecify.annotations.NullMarked;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants;
import frc.robot.subsystems.swerve.util.LatencyCompensation;
import frc.robot.util.constants.CANcoderConstants;
import frc.robot.util.constants.PIDConstants;
import frc.robot.util.constants.TalonFXConstants;

/** Swerve Module */
@NullMarked
public class SwerveModule {

    private final String inputsName;
    private final SwerveModuleIO io;
    private final CANcoderConstants encoderConstants;
    private final SwerveModuleInputsAutoLogged inputs = new SwerveModuleInputsAutoLogged();

    /**
     * Swerve Module
     *
     * @param moduleId index into the motor constants
     * @param io IO implementation
     */
    public SwerveModule(int moduleId, SwerveModuleIO io) {
        this.inputsName = "Swerve/Module" + moduleId;
        this.io = io;
        this.encoderConstants = Constants.Swerve.modulesConstants[moduleId].encoder;
    }

    /**
     * Update inputs for a Swerve Module.
     */
    public void updateInputs() {
        this.io.updateInputs(this.inputs);
        Logger.processInputs(this.inputsName, this.inputs);
    }

    /**
     * Set the desired state of the Swerve Module
     *
     * @param desiredState The desired {@link SwerveModuleState} for the module
     */
    public void setDesiredState(SwerveModuleState desiredState) {
        Rotation2d currentAngle = getState().angle;
        desiredState.optimize(currentAngle);
        desiredState.cosineScale(currentAngle);
        this.io.runAnglePosition(desiredState.angle);
        this.io.runDriveVelocity(
            desiredState.speedMetersPerSecond / Constants.Swerve.wheelRadius.in(Meters), 0);
    }

    /** Get the current Swerve Module State */
    public SwerveModuleState getState() {
        return new SwerveModuleState(
            inputs.driveVelocityRadPerSec * Constants.Swerve.wheelRadius.in(Meters),
            inputs.anglePosition);
    }

    /** Get the current Swerve Module Position */
    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(
            inputs.drivePositionRad * Constants.Swerve.wheelRadius.in(Meters),
            inputs.anglePosition);
    }

    /** Run motor at given voltage with angle motor pointing forward */
    public void runCharacterization(double output) {
        io.runDriveOpenLoop(output);
        io.runAnglePosition(Rotation2d.kZero);
    }

    /** Returns the module position in radians. */
    public double getWheelRadiusCharacterizationPosition() {
        return inputs.drivePositionRad;
    }

    /** Returns the module velocity in rotations/sec (Phoenix native units). */
    public double getFFCharacterizationVelocity() {
        return Units.radiansToRotations(inputs.driveVelocityRadPerSec);
    }

    /** Set drive motor brake mode */
    public void setBrakeMode(boolean enabled) {
        this.io.setDriveBrakeMode(enabled);
    }

    /** Set angle motor brake mode */
    public void setFreeSpin(boolean enabled) {
        this.io.setAngleBrakeMode(!enabled);
    }

    /** Apply shared drive motor settings and gains */
    public void applyDriveConstants(TalonFXConstants motor, PIDConstants pid) {
        this.io.applyDriveConstants(motor, pid);
    }

    /** Apply shared angle motor settings and gains */
    public void applyAngleConstants(TalonFXConstants motor, PIDConstants pid) {
        this.io.applyAngleConstants(motor, pid);
    }

    private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[0];

    /**
     * Periodic function (doesn't update inputs).
     *
     * <p>
     * Builds this cycle's odometry positions, extrapolating each drive and angle sample from when
     * it was measured to its sample time using the sampled velocity (see
     * {@link LatencyCompensation}).
     *
     * @param sampleTimestamps when the odometry thread took each sample (FPGA seconds)
     */
    public void periodic(double[] sampleTimestamps) {
        encoderConstants.ifDirty(io::applyEncoderConstants);

        int sampleCount = inputs.odometryDrivePositionsRad.length;
        double[] angleRads = new double[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            angleRads[i] = inputs.odometryAnglePositions[i].getRadians();
        }
        double wheelRadiusMeters = Constants.Swerve.wheelRadius.in(Meters);
        odometryPositions = new SwerveModulePosition[sampleCount];
        for (int i = 0; i < sampleCount; i++) {
            double driveRad = LatencyCompensation.compensate(inputs.odometryDrivePositionsRad,
                inputs.odometryDriveVelocityRadsPerSec, inputs.odometryDriveTimestamps,
                sampleTimestamps, i);
            double angleRad = LatencyCompensation.compensate(angleRads,
                inputs.odometryAngleVelocityRadsPerSec, inputs.odometryAngleTimestamps,
                sampleTimestamps, i);
            odometryPositions[i] = new SwerveModulePosition(driveRad * wheelRadiusMeters,
                Rotation2d.fromRadians(angleRad));
        }
    }

    /** Get swerve module position at timestamp index i */
    public SwerveModulePosition getOdometryPosition(int i) {
        return odometryPositions[i];
    }

}
