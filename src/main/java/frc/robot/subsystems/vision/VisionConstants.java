// Based on RebuildCode's VisionConstants.java (FRC 6328's AdvantageKit vision template).

package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;

import frc.robot.PracticeFieldArena;

public class VisionConstants {
    // Camera name, must match the name set in the Limelight's web page ("limelight" is the default)
    public static final String camera0Name = "limelight";

    // Hub AprilTags on our field (IRISH manual 3.10: REBUILT tags 9, 10, 25, 26)
    public static final int[] hubTagIds = {9, 10, 25, 26};

    // CHECK: the tag in the MIDDLE of each hub face, which aim assist points at. Each face has two
    // tags, one in the middle and one off to the side. Aiming at the side one would miss by ~14 in.
    // Check in AdvantageScope (Vision/Camera0/TagPoses) or on the real hub which IDs are centered.
    public static final int[] hubAimTagIds = {10, 26};

    // ---------------------------------------------------------------------------------------------
    // Robot to camera transform: WHERE THE LIMELIGHT IS ON THE ROBOT.
    // All zeros until we measure the real robot. Measure from the center of the robot's frame,
    // on the floor, to the center of the Limelight's lens.
    // Put the same numbers in the Limelight web page too (Settings > camera pose in robot space),
    // because the Limelight does its own robot-pose math with those. Double-check the Limelight's
    // sign for "side" and "pitch" there, its axes aren't exactly the same as WPILib's.
    // ---------------------------------------------------------------------------------------------
    /** How far in front of the robot's center the lens is. Behind the center = negative. */
    public static final double cameraForwardMeters = 0.0;
    /** How far left of the robot's center the lens is. Right of center = negative. */
    public static final double cameraLeftMeters = 0.0;
    /** Height of the lens above the floor. */
    public static final double cameraUpMeters = 0.0;
    /** Camera tipped sideways. Almost always 0. */
    public static final double cameraRollDegrees = 0.0;
    /** Camera tilt. In WPILib, tilted UP is NEGATIVE (a camera aimed 20 degrees up is -20). */
    public static final double cameraPitchDegrees = 0.0;
    /** Which way the camera faces. 0 = straight forward, 180 = backward, + = turned left. */
    public static final double cameraYawDegrees = 0.0;

    public static final Transform3d robotToCamera0 = new Transform3d(
        new Translation3d(cameraForwardMeters, cameraLeftMeters, cameraUpMeters),
        new Rotation3d(
            Math.toRadians(cameraRollDegrees),
            Math.toRadians(cameraPitchDegrees),
            Math.toRadians(cameraYawDegrees)));

    // Centers of the two REBUILT hubs, from the official tag layout.
    // These MUST stay above aprilTagLayout: Java sets static fields top to bottom, and
    // practiceFieldLayout() needs them (below it they were still null and crashed the robot code).
    private static final Translation2d REBUILT_RED_HUB = new Translation2d(11.9155, 4.035);
    private static final Translation2d REBUILT_BLUE_HUB = new Translation2d(4.6255, 4.035);

    // AprilTag layout of our practice field: REBUILT's hub tags moved onto our one hub in the middle.
    public static final AprilTagFieldLayout aprilTagLayout = practiceFieldLayout();

    // Basic filtering thresholds for robot poses from the Limelight
    public static final double maxAmbiguity = 0.3;
    public static final double maxZError = 0.75;

    /** No new frame from the Limelight for this long = disconnected. */
    public static final double disconnectedAfterSeconds = 0.25;

    /** Simulation only (VisionIOSim). The fake camera uses robotToCamera0 above for its mount. */
    public static class VisionSimConstants {
        /** Limelight 2 field of view. */
        public static final double horizontalFovDegrees = 59.6;
        public static final double verticalFovDegrees = 49.7;
        /** Farther than this, the fake camera can't read a tag. */
        public static final double maxRangeMeters = 5.0;
        /** A tag seen more edge-on than this can't be read. */
        public static final double maxViewAngleDegrees = 70.0;
    }

    /** REBUILT's hub tags shifted onto our practice hub. 9 and 10 face the red wall, 25 and 26 face blue. */
    private static AprilTagFieldLayout practiceFieldLayout() {
        AprilTagFieldLayout rebuilt = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
        Translation2d practiceHub =
            new Translation2d(PracticeFieldArena.FIELD_LENGTH / 2, PracticeFieldArena.FIELD_WIDTH / 2);
        List<AprilTag> tags = new ArrayList<>();
        for (int id : hubTagIds) {
            Pose3d rebuiltPose = rebuilt.getTagPose(id).orElseThrow();
            Translation2d rebuiltHub =
                rebuiltPose.getX() > rebuilt.getFieldLength() / 2 ? REBUILT_RED_HUB : REBUILT_BLUE_HUB;
            Translation2d shift = practiceHub.minus(rebuiltHub);
            tags.add(new AprilTag(id, new Pose3d(
                rebuiltPose.getTranslation().plus(new Translation3d(shift.getX(), shift.getY(), 0.0)),
                rebuiltPose.getRotation())));
        }
        return new AprilTagFieldLayout(tags, PracticeFieldArena.FIELD_LENGTH, PracticeFieldArena.FIELD_WIDTH);
    }
}
