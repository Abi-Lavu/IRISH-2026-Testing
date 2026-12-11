// Based on FRC 6328's AdvantageKit vision template (VisionIOPhotonVision.java).
// Changes for our robot: our Limelight 2 runs PhotonVision instead of the Limelight software,
// so this reads the camera through PhotonLib. It fills in the same VisionIOInputs that
// VisionIOLimelight did, so Vision, Superstructure and aim assist don't change.
// No multi-tag pose (that needs the field layout uploaded to PhotonVision); single-tag poses
// are worked out here from VisionConstants.aprilTagLayout and only logged, same as before.

package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import java.util.LinkedList;
import java.util.List;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonTrackedTarget;

/** IO implementation for the real camera running PhotonVision. */
public class VisionIOPhotonVision implements VisionIO {
    private final PhotonCamera camera;
    private final Transform3d robotToCamera;

    /**
     * @param name The camera's nickname in the PhotonVision web page (must match exactly).
     * @param robotToCamera Where the camera is on the robot.
     */
    public VisionIOPhotonVision(String name, Transform3d robotToCamera) {
        camera = new PhotonCamera(name);
        this.robotToCamera = robotToCamera;
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        inputs.connected = camera.isConnected();

        // PhotonVision can send several frames between robot loops. Use the newest one for the
        // tag list, and turn every frame into a pose observation (logged only).
        var results = camera.getAllUnreadResults();
        List<PoseObservation> poseObservations = new LinkedList<>();

        for (var result : results) {
            if (!result.hasTargets()) {
                continue;
            }
            // Single-tag robot pose from the best tag: tag's field pose -> camera -> robot.
            PhotonTrackedTarget best = result.getBestTarget();
            var tagPose = VisionConstants.aprilTagLayout.getTagPose(best.getFiducialId());
            if (tagPose.isPresent()) {
                Transform3d cameraToTarget = best.getBestCameraToTarget();
                Pose3d robotPose = tagPose.get()
                        .transformBy(cameraToTarget.inverse())
                        .transformBy(robotToCamera.inverse());
                poseObservations.add(new PoseObservation(
                        result.getTimestampSeconds(),
                        robotPose,
                        best.getPoseAmbiguity(),
                        1,
                        cameraToTarget.getTranslation().getNorm(),
                        PoseObservationType.PHOTONVISION));
            }
        }
        inputs.poseObservations = poseObservations.toArray(new PoseObservation[0]);

        // Nothing new this loop: keep last loop's tags (PhotonVision runs slower than 50 Hz),
        // unless the camera is gone.
        if (results.isEmpty()) {
            if (!inputs.connected) {
                clearTargets(inputs);
            }
            return;
        }

        var latest = results.get(results.size() - 1);
        if (!inputs.connected || !latest.hasTargets()) {
            clearTargets(inputs);
            return;
        }

        // Angle to the best tag. PhotonVision's yaw is right = positive, same as Limelight tx.
        PhotonTrackedTarget best = latest.getBestTarget();
        inputs.latestTargetObservation = new TargetObservation(
                Rotation2d.fromDegrees(best.getYaw()), Rotation2d.fromDegrees(best.getPitch()));

        // Every tag it sees, with distance from the lens and left/right angle.
        // Distance comes from PhotonVision's 3D math, so the camera MUST be calibrated.
        List<PhotonTrackedTarget> targets = latest.getTargets();
        int count = targets.size();
        inputs.tagIds = new int[count];
        inputs.tagDistancesMeters = new double[count];
        inputs.tagTxDegrees = new double[count];
        for (int i = 0; i < count; i++) {
            PhotonTrackedTarget target = targets.get(i);
            inputs.tagIds[i] = target.getFiducialId();
            inputs.tagDistancesMeters[i] = target.getBestCameraToTarget().getTranslation().getNorm();
            inputs.tagTxDegrees[i] = target.getYaw();
        }
    }

    private static void clearTargets(VisionIOInputs inputs) {
        inputs.latestTargetObservation = new TargetObservation(new Rotation2d(), new Rotation2d());
        inputs.tagIds = new int[0];
        inputs.tagDistancesMeters = new double[0];
        inputs.tagTxDegrees = new double[0];
    }
}
