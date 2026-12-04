package frc.robot.subsystems.swerve;

import org.jspecify.annotations.NullMarked;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.subsystems.swerve.util.PhoenixOdometryThread;
import frc.robot.subsystems.swerve.util.PhoenixOdometryThread.SampleQueue;

/** Real Swerve Implementation */
@NullMarked
public final class SwerveReal implements SwerveIO {

    private final SampleQueue timestampQueue;

    /** Real Swerve Implementation */
    public SwerveReal(PhoenixOdometryThread odometryThread) {
        this.timestampQueue = odometryThread.makeTimestampQueue();
    }

    @Override
    public void updateInputs(SwerveInputs inputs) {
        inputs.timestamps = this.timestampQueue.copyValues();
        this.timestampQueue.clear();
    }

    @Override
    public void resetPose(Pose2d pose) {}

}
