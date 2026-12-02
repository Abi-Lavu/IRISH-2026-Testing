package frc.robot.subsystems.drive;

import org.littletonrobotics.junction.AutoLog;

import edu.wpi.first.math.geometry.Pose2d;


public interface DriveIO {
    @AutoLog
    class DriveIOInputs {
        public boolean[] connected = new boolean[4];
        public double[] appliedPercent = new double[4];
        public double[] statorAmps = new double[4];
        public double[] supplyAmps = new double[4];
        public double[] tempC = new double[4];
        public double[] busVolts = new double[4];
        public int[] faults = new int[4];
        public int[] stickyFaults = new int[4];

        /** Pigeon 2.0 gyro. Yaw goes UP when the robot turns counterclockwise (left), in degrees. */
        public boolean gyroConnected = false;
        public double yawDegrees = 0.0;
        public double yawRateDegPerSec = 0.0;

        /** Simulation only: where the fake robot is on the field. Stays at zero on the real robot. */
        public Pose2d simPose = Pose2d.kZero;
    }

    /** Read every motor's health into inputs. */
    default void updateInputs(DriveIOInputs inputs) {}

   
    default void setOutputs(double frontLeft, double frontRight, double backLeft, double backRight) {}
}
