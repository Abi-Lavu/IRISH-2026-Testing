package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.subsystems.vision.VisionConstants.VisionSimConstants;

/**
 * Fake Limelight for simulation. It knows where the hub tags are on our practice field
 * (VisionConstants.aprilTagLayout) and where the simulated robot is, and reports the tags the
 * camera could see, the way the real Limelight would. The camera sits at robotToCamera0.
 */
public class VisionIOSim implements VisionIO {
    private final Supplier<Pose2d> robotPose;

    /** @param robotPose where the simulated robot is (from the drive sim) */
    public VisionIOSim(Supplier<Pose2d> robotPose) {
        this.robotPose = robotPose;
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        Pose3d robot = new Pose3d(robotPose.get());
        Pose3d camera = robot.transformBy(VisionConstants.robotToCamera0);

        List<AprilTag> seen = new ArrayList<>();
        List<Double> distances = new ArrayList<>();
        double bestDistance = Double.MAX_VALUE, bestTx = 0, bestTy = 0;
        for (AprilTag tag : VisionConstants.aprilTagLayout.getTags()) {
            // The tag as the camera sees it: x forward, y left, z up.
            Pose3d inCamera = tag.pose.relativeTo(camera);
            double x = inCamera.getX(), y = inCamera.getY(), z = inCamera.getZ();
            if (x <= 0) {
                continue; // behind the camera
            }
            double tx = -Math.toDegrees(Math.atan2(y, x)); // Limelight: right is positive
            double ty = Math.toDegrees(Math.atan2(z, Math.hypot(x, y)));
            double distance = inCamera.getTranslation().getNorm();
            boolean inView = Math.abs(tx) <= VisionSimConstants.horizontalFovDegrees / 2
                && Math.abs(ty) <= VisionSimConstants.verticalFovDegrees / 2;
            if (!inView || distance > VisionSimConstants.maxRangeMeters || !facesCamera(tag.pose, camera)) {
                continue;
            }
            seen.add(tag);
            distances.add(distance);
            if (distance < bestDistance) {
                bestDistance = distance;
                bestTx = tx;
                bestTy = ty;
            }
        }

        inputs.connected = true;
        inputs.latestTargetObservation =
            new TargetObservation(Rotation2d.fromDegrees(bestTx), Rotation2d.fromDegrees(bestTy));
        inputs.tagIds = new int[seen.size()];
        inputs.tagDistancesMeters = new double[seen.size()];
        for (int i = 0; i < seen.size(); i++) {
            inputs.tagIds[i] = seen.get(i).ID;
            inputs.tagDistancesMeters[i] = distances.get(i);
        }
        // A perfect Limelight would report exactly where the robot is.
        inputs.poseObservations = seen.isEmpty()
            ? new PoseObservation[0]
            : new PoseObservation[] {new PoseObservation(
                Timer.getFPGATimestamp(), robot, 0.0, seen.size(), average(distances), PoseObservationType.SIM)};

        // For AdvantageScope's 3D field: the camera and the tags it sees.
        Logger.recordOutput("Vision/Sim/CameraPose", camera);
        Logger.recordOutput("Vision/Sim/SeenTags", seen.stream().map(t -> t.pose).toArray(Pose3d[]::new));
    }

    /** A tag printed on the hub can only be read from the front, not from behind or edge-on. */
    private static boolean facesCamera(Pose3d tag, Pose3d camera) {
        Translation2d tagToCamera = camera.getTranslation().toTranslation2d().minus(tag.getTranslation().toTranslation2d());
        double angle = tagToCamera.getAngle().minus(tag.getRotation().toRotation2d()).getDegrees();
        return Math.abs(angle) < VisionSimConstants.maxViewAngleDegrees;
    }

    private static double average(List<Double> values) {
        double sum = 0;
        for (double v : values) {
            sum += v;
        }
        return sum / values.size();
    }
}
