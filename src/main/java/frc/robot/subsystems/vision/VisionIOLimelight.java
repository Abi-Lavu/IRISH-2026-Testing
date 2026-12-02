// Based on RebuildCode's VisionIOLimelight.java (FRC 6328's AdvantageKit vision template).
// Changes for our robot: no gyro, so MegaTag 2 (which needs the robot's heading) is removed,
// and the tags it sees come from "rawfiducials", which works even without a field map.

package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.RobotController;
import java.util.LinkedList;
import java.util.List;

/** IO implementation for the real Limelight 2. Everything comes over NetworkTables, no vendor library needed. */
public class VisionIOLimelight implements VisionIO {
    /** Each tag in "rawfiducials" is 7 numbers: id, txnc, tync, ta, distToCamera, distToRobot, ambiguity. */
    private static final int kValuesPerFiducial = 7;

    private final DoubleSubscriber heartbeatSubscriber;
    private final DoubleSubscriber txSubscriber;
    private final DoubleSubscriber tySubscriber;
    private final DoubleArraySubscriber rawFiducialsSubscriber;
    private final DoubleArraySubscriber megatag1Subscriber;

    /**
     * Creates a new VisionIOLimelight.
     *
     * @param name The configured name of the Limelight.
     */
    public VisionIOLimelight(String name) {
        var table = NetworkTableInstance.getDefault().getTable(name);
        heartbeatSubscriber = table.getDoubleTopic("hb").subscribe(0.0);
        txSubscriber = table.getDoubleTopic("tx").subscribe(0.0);
        tySubscriber = table.getDoubleTopic("ty").subscribe(0.0);
        rawFiducialsSubscriber = table.getDoubleArrayTopic("rawfiducials").subscribe(new double[] {});
        megatag1Subscriber = table.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[] {});
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
        // The heartbeat goes up by one every frame. Connected = it changed in the last 250 ms.
        inputs.connected = (RobotController.getFPGATime() - heartbeatSubscriber.getLastChange()) * 1.0e-6
                < VisionConstants.disconnectedAfterSeconds;

        // Update target observation
        inputs.latestTargetObservation = new TargetObservation(
                Rotation2d.fromDegrees(txSubscriber.get()), Rotation2d.fromDegrees(tySubscriber.get()));

        // Every tag it sees right now, with its distance from the lens
        double[] raw = inputs.connected ? rawFiducialsSubscriber.get() : new double[] {};
        int count = raw.length / kValuesPerFiducial;
        inputs.tagIds = new int[count];
        inputs.tagDistancesMeters = new double[count];
        inputs.tagTxDegrees = new double[count];
        for (int i = 0; i < count; i++) {
            inputs.tagIds[i] = (int) raw[i * kValuesPerFiducial];
            inputs.tagDistancesMeters[i] = raw[i * kValuesPerFiducial + 4];
            inputs.tagTxDegrees[i] = raw[i * kValuesPerFiducial + 1]; // txnc
        }

        // Read new pose observations from NetworkTables
        List<PoseObservation> poseObservations = new LinkedList<>();
        for (var rawSample : megatag1Subscriber.readQueue()) {
            if (rawSample.value.length < 11 || rawSample.value[7] == 0) continue;
            poseObservations.add(new PoseObservation(
                    // Timestamp, based on server timestamp of publish and latency
                    rawSample.timestamp * 1.0e-6 - rawSample.value[6] * 1.0e-3,

                    // 3D pose estimate
                    parsePose(rawSample.value),

                    // Ambiguity, using only the first tag because ambiguity isn't applicable for multitag
                    rawSample.value.length >= 18 ? rawSample.value[17] : 0.0,

                    // Tag count
                    (int) rawSample.value[7],

                    // Average tag distance
                    rawSample.value[9],

                    // Observation type
                    PoseObservationType.MEGATAG_1));
        }
        inputs.poseObservations = poseObservations.toArray(new PoseObservation[0]);
    }

    /** Parses the 3D pose from a Limelight botpose array. */
    private static Pose3d parsePose(double[] rawLLArray) {
        return new Pose3d(
                rawLLArray[0],
                rawLLArray[1],
                rawLLArray[2],
                new Rotation3d(
                        Units.degreesToRadians(rawLLArray[3]),
                        Units.degreesToRadians(rawLLArray[4]),
                        Units.degreesToRadians(rawLLArray[5])));
    }
}
