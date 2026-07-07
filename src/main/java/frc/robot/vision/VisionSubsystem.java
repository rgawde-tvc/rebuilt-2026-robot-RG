package frc.robot.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class VisionSubsystem extends SubsystemBase {

    /**
     * Functional interface for injecting vision measurements into the drivetrain.
     *
     * <p>Carries all metadata needed for trust computation (distance, ambiguity, target count),
     * ensuring measurements route through the full trust pipeline rather than the base-class {@code
     * addVisionMeasurement(Pose2d, double)} bypass.
     */
    @FunctionalInterface
    public interface VisionMeasurementConsumer {
        void accept(
                Pose2d pose,
                double timestampSeconds,
                double distanceMeters,
                double ambiguity,
                int numTargets);
    }

    private final VisionMeasurementConsumer addVisionMeasurement;

    /** All vision cameras mapped directly to your unified Constants layout */
    private final Camera[] cameras;

    /**
     * @param addVisionMeasurement Callback that injects a vision measurement into the drivetrain's
     * trust-aware estimator, e.g. {@code drivetrain::addVisionMeasurement}
     */
    public VisionSubsystem(VisionMeasurementConsumer addVisionMeasurement) {
        this.addVisionMeasurement = addVisionMeasurement;

        // Initialize camera array using your new separate translation and rotation constants
        this.cameras = new Camera[] {
            new Camera("Intake", Constants.Vision.CAMERA_1_POS, Constants.Vision.CAMERA_1_ROT),
            new Camera("Back", Constants.Vision.CAMERA_2_POS, Constants.Vision.CAMERA_2_ROT),
            new Camera("Right", Constants.Vision.CAMERA_3_POS, Constants.Vision.CAMERA_3_ROT)
        };
    }

    @Override
    public void periodic() {
        // Safe master toggle exit route
        if (!Constants.Toggles.USE_VISION) {
            return;
        }

        for (Camera camera : cameras) {
            for (Camera.VisionMeasurement measurement : camera.update()) {
                addVisionMeasurement.accept(
                        measurement.pose(),
                        measurement.timestampSeconds(),
                        measurement.distanceMeters(),
                        measurement.ambiguity(),
                        measurement.numTargets());
            }
        }
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        for (Camera camera : cameras) {
            SmartDashboard.putData("Vision/" + camera.getName(), camera);
        }
    }
}