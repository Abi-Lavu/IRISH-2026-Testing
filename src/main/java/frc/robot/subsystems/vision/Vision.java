// Based on RebuildCode's Vision.java (FRC 6328's AdvantageKit vision template).
// Changes for our robot: it only detects tags and logs what it sees. The robot poses are checked
// and logged but NOT sent to the drive (no gyro or encoders to fuse them with, no drive-to-pose yet).

package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.*;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.LinkedList;
import java.util.List;
import java.util.OptionalDouble;
import org.littletonrobotics.junction.Logger;

public class Vision extends SubsystemBase {
    public enum State {
        DISCONNECTED,
        NO_TARGET,
        HUB_TARGET
    }

    private final VisionIO[] io;
    private final VisionIOInputsAutoLogged[] inputs;
    private final Alert[] disconnectedAlerts;
    private final BooleanPublisher hasTargetPublisher =
            NetworkTableInstance.getDefault().getBooleanTopic("/Vision/HasTarget").publish();

    private State state = State.DISCONNECTED;
    private OptionalDouble hubDistanceMeters = OptionalDouble.empty();
    private OptionalDouble aimTagTxDegrees = OptionalDouble.empty();
    private OptionalDouble aimTagDistanceMeters = OptionalDouble.empty();

    public Vision(VisionIO... io) {
        this.io = io;

        // Initialize inputs
        this.inputs = new VisionIOInputsAutoLogged[io.length];
        for (int i = 0; i < inputs.length; i++) {
            inputs[i] = new VisionIOInputsAutoLogged();
        }

        // Initialize disconnected alerts
        this.disconnectedAlerts = new Alert[io.length];
        for (int i = 0; i < inputs.length; i++) {
            disconnectedAlerts[i] =
                    new Alert("Vision camera " + Integer.toString(i) + " is disconnected.", AlertType.kWarning);
        }
    }

    /**
     * Returns the X angle to the best target, which can be used for simple servoing with vision.
     *
     * @param cameraIndex The index of the camera to use.
     */
    public Rotation2d getTargetX(int cameraIndex) {
        return inputs[cameraIndex].latestTargetObservation.tx();
    }

    /** IDs of every tag this camera sees right now. */
    public int[] getTagIds(int cameraIndex) {
        return inputs[cameraIndex].tagIds;
    }

    public boolean hasTarget(int cameraIndex) {
        return inputs[cameraIndex].tagIds.length > 0;
    }

    public State getState() {
        return state;
    }

    /** True when any camera sees a hub tag. */
    public boolean hasHubTarget() {
        return state == State.HUB_TARGET;
    }

    /** Distance from the lens to the closest hub tag, or empty when no hub tag is seen. */
    public OptionalDouble getHubDistanceMeters() {
        return hubDistanceMeters;
    }

    /** Camera's left/right angle to the middle hub tag (right = positive), or empty when it isn't seen. */
    public OptionalDouble getAimTagTxDegrees() {
        return aimTagTxDegrees;
    }

    /** Distance from the lens to the middle hub tag, or empty when it isn't seen. */
    public OptionalDouble getAimTagDistanceMeters() {
        return aimTagDistanceMeters;
    }

    @Override
    public void periodic() {
        for (int i = 0; i < io.length; i++) {
            io[i].updateInputs(inputs[i]);
            Logger.processInputs("Vision/Camera" + Integer.toString(i), inputs[i]);
        }

        // Initialize logging values
        List<Pose3d> allTagPoses = new LinkedList<>();
        List<Pose3d> allRobotPoses = new LinkedList<>();
        List<Pose3d> allRobotPosesAccepted = new LinkedList<>();
        List<Pose3d> allRobotPosesRejected = new LinkedList<>();
        boolean anyConnected = false;
        double closestHubTag = Double.MAX_VALUE;
        double closestAimTag = Double.MAX_VALUE;
        double closestAimTagTx = 0.0;

        // Loop over cameras
        for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
            // Update disconnected alert
            disconnectedAlerts[cameraIndex].set(!inputs[cameraIndex].connected);
            anyConnected |= inputs[cameraIndex].connected;

            // Initialize logging values
            List<Pose3d> tagPoses = new LinkedList<>();
            List<Pose3d> robotPoses = new LinkedList<>();
            List<Pose3d> robotPosesAccepted = new LinkedList<>();
            List<Pose3d> robotPosesRejected = new LinkedList<>();

            // Add tag poses, and find the closest hub tag
            int[] tagIds = inputs[cameraIndex].tagIds;
            for (int t = 0; t < tagIds.length; t++) {
                var tagPose = aprilTagLayout.getTagPose(tagIds[t]);
                if (tagPose.isPresent()) {
                    tagPoses.add(tagPose.get());
                }
                if (isHubTag(tagIds[t]) && t < inputs[cameraIndex].tagDistancesMeters.length) {
                    closestHubTag = Math.min(closestHubTag, inputs[cameraIndex].tagDistancesMeters[t]);
                }
                if (isAimTag(tagIds[t])
                        && t < inputs[cameraIndex].tagDistancesMeters.length
                        && t < inputs[cameraIndex].tagTxDegrees.length
                        && inputs[cameraIndex].tagDistancesMeters[t] < closestAimTag) {
                    closestAimTag = inputs[cameraIndex].tagDistancesMeters[t];
                    closestAimTagTx = inputs[cameraIndex].tagTxDegrees[t];
                }
            }

            // Loop over pose observations
            for (var observation : inputs[cameraIndex].poseObservations) {
                // Check whether to reject pose
                boolean rejectPose = observation.tagCount() == 0 // Must have at least one tag
                        || (observation.tagCount() == 1
                                && observation.ambiguity() > maxAmbiguity) // Cannot be high ambiguity
                        || Math.abs(observation.pose().getZ()) > maxZError // Must have realistic Z coordinate

                        // Must be within the field boundaries
                        || observation.pose().getX() < 0.0
                        || observation.pose().getX() > aprilTagLayout.getFieldLength()
                        || observation.pose().getY() < 0.0
                        || observation.pose().getY() > aprilTagLayout.getFieldWidth();

                // Add pose to log
                robotPoses.add(observation.pose());
                if (rejectPose) {
                    robotPosesRejected.add(observation.pose());
                } else {
                    robotPosesAccepted.add(observation.pose());
                }
            }

            // Log camera data
            Logger.recordOutput(
                    "Vision/Camera" + Integer.toString(cameraIndex) + "/TagPoses",
                    tagPoses.toArray(new Pose3d[tagPoses.size()]));
            Logger.recordOutput(
                    "Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPoses",
                    robotPoses.toArray(new Pose3d[robotPoses.size()]));
            Logger.recordOutput(
                    "Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPosesAccepted",
                    robotPosesAccepted.toArray(new Pose3d[robotPosesAccepted.size()]));
            Logger.recordOutput(
                    "Vision/Camera" + Integer.toString(cameraIndex) + "/RobotPosesRejected",
                    robotPosesRejected.toArray(new Pose3d[robotPosesRejected.size()]));
            allTagPoses.addAll(tagPoses);
            allRobotPoses.addAll(robotPoses);
            allRobotPosesAccepted.addAll(robotPosesAccepted);
            allRobotPosesRejected.addAll(robotPosesRejected);
        }

        // Hub state, for the Superstructure and the dashboard
        boolean seesHub = closestHubTag != Double.MAX_VALUE;
        hubDistanceMeters = seesHub ? OptionalDouble.of(closestHubTag) : OptionalDouble.empty();
        boolean seesAimTag = closestAimTag != Double.MAX_VALUE;
        aimTagTxDegrees = seesAimTag ? OptionalDouble.of(closestAimTagTx) : OptionalDouble.empty();
        aimTagDistanceMeters = seesAimTag ? OptionalDouble.of(closestAimTag) : OptionalDouble.empty();
        if (!anyConnected) {
            state = State.DISCONNECTED;
        } else if (seesHub) {
            state = State.HUB_TARGET;
        } else {
            state = State.NO_TARGET;
        }
        hasTargetPublisher.set(seesHub);

        // Log summary data
        Logger.recordOutput("Vision/State", state);
        Logger.recordOutput("Vision/HubDistanceMeters", hubDistanceMeters.orElse(0.0));
        Logger.recordOutput("Vision/SeesAimTag", seesAimTag);
        Logger.recordOutput("Vision/AimTagTxDegrees", aimTagTxDegrees.orElse(0.0));
        Logger.recordOutput("Vision/Summary/TagPoses", allTagPoses.toArray(new Pose3d[allTagPoses.size()]));
        Logger.recordOutput("Vision/Summary/RobotPoses", allRobotPoses.toArray(new Pose3d[allRobotPoses.size()]));
        Logger.recordOutput(
                "Vision/Summary/RobotPosesAccepted",
                allRobotPosesAccepted.toArray(new Pose3d[allRobotPosesAccepted.size()]));
        Logger.recordOutput(
                "Vision/Summary/RobotPosesRejected",
                allRobotPosesRejected.toArray(new Pose3d[allRobotPosesRejected.size()]));
    }

    private static boolean isAimTag(int id) {
        for (int aimId : hubAimTagIds) {
            if (id == aimId) {
                return true;
            }
        }
        return false;
    }

    private static boolean isHubTag(int id) {
        for (int hubId : hubTagIds) {
            if (id == hubId) {
                return true;
            }
        }
        return false;
    }


    // Check standard deviation for gyro/apriltag vision. take from rebuild code
}
