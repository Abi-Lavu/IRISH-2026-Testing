// Based on RebuildCode's VisionIO.java (FRC 6328's AdvantageKit vision template).

package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

public interface VisionIO {
    @AutoLog
    class VisionIOInputs {
        /** The camera is on the network and sending new frames. */
        public boolean connected = false;
        /** Angle to the main tag the camera is tracking (tx/ty, right/up = positive). Zero when it sees nothing. */
        public TargetObservation latestTargetObservation = new TargetObservation(new Rotation2d(), new Rotation2d());
        /** Robot poses the Limelight worked out from the tags (MegaTag 1). Logged only, nothing uses them yet. */
        public PoseObservation[] poseObservations = new PoseObservation[0];
        /** IDs of every tag the camera sees right now. */
        public int[] tagIds = new int[0];
        /** Straight-line distance from the lens to each tag in tagIds, same order. */
        public double[] tagDistancesMeters = new double[0];
        /** Left/right angle from the camera to each tag in tagIds, same order. Right = positive. */
        public double[] tagTxDegrees = new double[0];
    }

    /** Represents the angle to a simple target, not used for pose estimation. */
    record TargetObservation(Rotation2d tx, Rotation2d ty) {}

    /** Represents a robot pose sample used for pose estimation. */
    record PoseObservation(
            double timestamp,
            Pose3d pose,
            double ambiguity,
            int tagCount,
            double averageTagDistance,
            PoseObservationType type) {}

    enum PoseObservationType {
        MEGATAG_1,
        PHOTONVISION,
        SIM
    }

    default void updateInputs(VisionIOInputs inputs) {}
}
