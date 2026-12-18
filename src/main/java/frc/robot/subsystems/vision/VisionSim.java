package frc.robot.subsystems.vision;

import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Milliseconds;
import java.util.function.Supplier;
import org.jspecify.annotations.NullMarked;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.Constants;

/**
 * Vision simulation using PhotonVision's built-in simulator.
 *
 * <p>
 * Each camera in {@link Constants.Vision#cameraConstants} is simulated from the robot's
 * ground-truth pose, with the configured resolution, field of view, frame rate, latency, and
 * calibration error. Results are published to NetworkTables like a real coprocessor and read back
 * through {@link VisionReal}.
 */
@NullMarked
public class VisionSim extends VisionReal {

    private final Supplier<Pose2d> groundTruthPose;
    private final VisionSystemSim visionSim = new VisionSystemSim("main");

    /**
     * Vision simulation using PhotonVision's built-in simulator.
     *
     * @param groundTruthPose the simulated robot's actual pose
     */
    public VisionSim(Supplier<Pose2d> groundTruthPose) {
        this.groundTruthPose = groundTruthPose;
        visionSim.addAprilTags(Constants.Vision.fieldLayout);

        CameraConstants[] constants = Constants.Vision.cameraConstants;
        for (int i = 0; i < constants.length; i++) {
            CameraConstants c = constants[i];
            SimCameraProperties props = new SimCameraProperties();
            props.setCalibration(c.width, c.height,
                diagonalFov(c.horizontalFieldOfView, c.width, c.height));
            props.setCalibError(c.calibrationErrorMean, c.calibrationErrorStdDev);
            props.setFPS(c.simFps.in(Hertz));
            props.setAvgLatencyMs(c.simLatency.in(Milliseconds));
            props.setLatencyStdDevMs(c.latencyStdDev.in(Milliseconds));
            // Use the robot's field layout for multi-tag estimates, not PhotonVision's default.
            PhotonCameraSim cameraSim =
                new PhotonCameraSim(cameras[i], props, Constants.Vision.fieldLayout);
            // Rendering video streams is slow and unused.
            cameraSim.enableRawStream(false);
            cameraSim.enableProcessedStream(false);
            visionSim.addCamera(cameraSim, c.robotToCamera);
        }
    }

    /** Converts a horizontal field of view to the diagonal one PhotonVision expects. */
    private static Rotation2d diagonalFov(Rotation2d horizontal, int width, int height) {
        double halfTan = Math.tan(horizontal.getRadians() / 2.0) * Math.hypot(width, height) / width;
        return Rotation2d.fromRadians(2.0 * Math.atan(halfTan));
    }

    @Override
    public void updateInputs(CameraInputs[] inputs) {
        visionSim.update(groundTruthPose.get());
        super.updateInputs(inputs);
    }

}
