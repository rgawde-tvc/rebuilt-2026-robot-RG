package frc.robot.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

public class Camera implements Sendable {
    private final PhotonCamera camera;
    private final PhotonPoseEstimator poseEstimator;

    /** A vision measurement with all metadata needed for trust computation. */
    public record VisionMeasurement(
            Pose2d pose,
            double timestampSeconds,
            double distanceMeters,
            double ambiguity,
            int numTargets) {}

    /**
     * Create a new Camera representing a physical vision camera on the robot.
     *
     * @param cameraName The name of the camera as configured in PhotonVision
     * @param cameraPos The Translation3d position from Constants
     * @param cameraRot The Rotation3d orientation from Constants
     */
    public Camera(String cameraName, Translation3d cameraPos, Rotation3d cameraRot) {
        this.camera = new PhotonCamera(cameraName);
        
        // Combine the separate Translation3d and Rotation3d from your new Constants layout
        Transform3d robotToCameraTransform = new Transform3d(cameraPos, cameraRot);

        this.poseEstimator =
                new PhotonPoseEstimator(
                        AprilTagFieldLayout.loadFromResource(AprilTagFields.k2026Reefscape.m_resourceFile),
                        PhotonPoseEstimator.PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR,
                        camera,
                        robotToCameraTransform);
    }

    /**
     * Updates the camera and returns vision measurements from the latest unread results. Should be
     * called periodically.
     *
     * @return The latest vision measurements, including distance, ambiguity, and target count
     */
    public List<VisionMeasurement> update() {
        ArrayList<VisionMeasurement> measurements = new ArrayList<>();
        for (PhotonPipelineResult result : camera.getAllUnreadResults()) {
            if (!shouldUseResult(result)) {
                continue;
            }
            Optional<EstimatedRobotPose> optionalEstimate =
                    poseEstimator.update(result); // Using standard update for multi-tag workflows
            
            if (optionalEstimate.isEmpty()) {
                continue;
            }
            EstimatedRobotPose estimate = optionalEstimate.get();
            double averageDistance =
                    estimate.targetsUsed.stream()
                            .mapToDouble(t -> t.getBestCameraToTarget().getTranslation().getNorm())
                            .average()
                            .orElse(1.0); // Safe fallback if empty
            
            double ambiguity = result.getBestTarget().getPoseAmbiguity();
            int numTargets = estimate.targetsUsed.size();
            measurements.add(
                    new VisionMeasurement(
                            estimate.estimatedPose.toPose2d(),
                            estimate.timestampSeconds,
                            averageDistance,
                            ambiguity,
                            numTargets));
        }
        return measurements;
    }

    /**
     * Decides whether to use the given pipeline result for pose estimation.
     *
     * @param result the pipeline result to evaluate
     * @return true if the result should be used, false otherwise
     */
    public boolean shouldUseResult(PhotonPipelineResult result) {
        // Hardcoded inline safe default bound (0.2) since standalone configurations were cleared
        return result.hasTargets() && result.getBestTarget().getPoseAmbiguity() < 0.2;
    }

    public String getName() {
        return camera.getName();
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.addBooleanProperty("connected", camera::isConnected, null);
    }
}