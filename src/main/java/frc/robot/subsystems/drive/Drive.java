package frc.robot.subsystems.drive;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.drive.MecanumDrive.WheelSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants.AimConstants;
import frc.robot.Constants.DriveConstants;

/** Mecanum drive, based on 8866CJ/Irish27's Drive.java. */
public class Drive extends SubsystemBase {
    public enum State { MANUAL, SLOW }

    private final DriveIO io;
    private final DriveIOInputsAutoLogged inputs = new DriveIOInputsAutoLogged();
    private final DoubleSupplier forward, strafe, turn;
    private State state = State.MANUAL;
    /** Set by the Superstructure while shooting: forces slow driving even if LB isn't held. */
    private boolean forceSlow = false;

    /**
     * Aim assist: the gyro heading (degrees) the Superstructure wants to face, or null when the
     * driver is turning. While set, this replaces the right stick's turn. Sticks still drive.
     */
    private Double aimHeadingDegrees = null;
    private double autoForward = 0.0;
    private final PIDController aimController = new PIDController(AimConstants.kP, 0.0, AimConstants.kD);

    /**
     * @param forward forward is positive, -1 to 1
     * @param strafe left is positive, -1 to 1
     * @param turn counterclockwise is positive, -1 to 1
     */
    public Drive(DriveIO io, DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier turn) {
        this.io = io;
        this.forward = forward;
        this.strafe = strafe;
        this.turn = turn;
        // Headings wrap around: 179 and -179 degrees are only 2 degrees apart.
        aimController.enableContinuousInput(-180.0, 180.0);
    }

    // Commands hold a state while scheduled and return to MANUAL when they end or are interrupted.

    /** Slower driving while held, for lining up. */
    public Command slowMode() {
        return hold(State.SLOW).withName("SlowMode");
    }
    public Command driveForwardTimed(double power, double seconds){
        return startEnd(() -> autoForward = power, () -> autoForward = 0.0)
            .withTimeout(seconds)
            .withName("DriveForwardTime");
    }

    private Command hold(State state) {
        return startEnd(() -> this.state = state, () -> this.state = State.MANUAL);
    }

    public State getState() {
        return state;
    }

    /** Superstructure calls this: true = drive slow no matter what (used while shooting). */
    public void setForceSlow(boolean forceSlow) {
        this.forceSlow = forceSlow;
    }

    /** Gyro heading in degrees. Goes up turning counterclockwise (left). */
    public double getYawDegrees() {
        return inputs.yawDegrees;
    }

    /** True when aim assist is on and the Pigeon is working, so the robot can aim itself. */
    public boolean canAim() {
        return AimConstants.aimAssistEnabled && inputs.gyroConnected;
    }

    /** Superstructure calls this: turn to face this gyro heading (degrees) instead of using the right stick. */
    public void setAimHeading(double headingDegrees) {
        if (aimHeadingDegrees == null) {
            aimController.reset();
        }
        aimHeadingDegrees = headingDegrees;
    }

    /** Superstructure calls this: give turning back to the driver. */
    public void clearAim() {
        aimHeadingDegrees = null;
    }

    public boolean hasAimHeading() {
        return aimHeadingDegrees != null;
    }

    /** True when facing the aim heading (within tolerance) and not still spinning. */
    public boolean isAimed() {
        return canAim()
            && aimHeadingDegrees != null
            && Math.abs(getAimErrorDegrees()) < AimConstants.aimToleranceDegrees
            && Math.abs(inputs.yawRateDegPerSec) < AimConstants.maxYawRateToShootDegPerSec;
    }

    /** How far (degrees) the robot still has to turn to face the aim heading. + = turn left. */
    private double getAimErrorDegrees() {
        if (aimHeadingDegrees == null) {
            return 0.0;
        }
        return MathUtil.inputModulus(aimHeadingDegrees - inputs.yawDegrees, -180.0, 180.0);
    }

    /** Turn power (counterclockwise +) that turns the robot toward the aim heading. */
    private double aimTurnPower() {
        double error = getAimErrorDegrees();
        if (Math.abs(error) < AimConstants.aimToleranceDegrees / 2) {
            return 0.0; // close enough, stop pushing
        }
        double power = aimController.calculate(inputs.yawDegrees, aimHeadingDegrees);
        // Always push at least minTurnPower, or the robot won't move for small errors.
        power += Math.copySign(AimConstants.minTurnPower, error);
        return MathUtil.clamp(power, -AimConstants.maxTurnPower, AimConstants.maxTurnPower);
    }

    /** Simulation only: where the fake robot is. Always zero on the real robot. */
    public Pose2d getSimPose() {
        return inputs.simPose;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Drive", inputs);

        double x = 0, y = 0, z = 0;
        // Drivers aren't allowed to drive during AUTO, so the sticks only count in teleop.
        if (DriverStation.isTeleopEnabled()) {
            switch (forceSlow ? State.SLOW : state) {
                case MANUAL -> {
                    x = forward.getAsDouble();
                    y = strafe.getAsDouble();
                    z = turn.getAsDouble();
                }
                case SLOW -> {
                    x = forward.getAsDouble() * DriveConstants.SlowModeScale;
                    y = strafe.getAsDouble() * DriveConstants.SlowModeScale;
                    z = turn.getAsDouble() * DriveConstants.SlowModeScale;
                }
            }
            // Aim assist takes over turning only (not slowed by slow mode).
            if (aimHeadingDegrees != null && canAim()) {
                z = aimTurnPower();
            }
        }
        if (DriverStation.isAutonomousEnabled()){
            x = autoForward;
        }
        WheelSpeeds wheels = mecanumIK(x, y, z);
        io.setOutputs(wheels.frontLeft, wheels.frontRight, wheels.rearLeft, wheels.rearRight);

        Logger.recordOutput("Drive/State", forceSlow ? State.SLOW : state);
        Logger.recordOutput("Drive/ForceSlow", forceSlow);
        Logger.recordOutput("Drive/Aim/Active", aimHeadingDegrees != null && canAim());
        Logger.recordOutput("Drive/Aim/HeadingDegrees", aimHeadingDegrees == null ? 0.0 : aimHeadingDegrees);
        Logger.recordOutput("Drive/Aim/ErrorDegrees", getAimErrorDegrees());
        Logger.recordOutput("Drive/Aim/IsAimed", isAimed());
        Logger.recordOutput("Drive/Command", new double[] {x, y, z});
        Logger.recordOutput("Drive/WheelSetpoints",
            new double[] {wheels.frontLeft, wheels.frontRight, wheels.rearLeft, wheels.rearRight});
        if (RobotBase.isSimulation()) {
            Logger.recordOutput("Drive/Pose", inputs.simPose);
        }
    }

    /**
     * Mecanum math: (forward, left, counterclockwise) -> 4 wheel outputs, scaled to fit -1..1.
     * Irish27 uses WPILib's MecanumDrive.driveCartesianIK here, but its strafe and turn came out
     * backwards on this robot in sim, so this does the same math with the signs that tested right.
     */
    static WheelSpeeds mecanumIK(double forward, double left, double ccw) {
        double fl = forward - left - ccw;
        double fr = forward + left + ccw;
        double bl = forward + left - ccw;
        double br = forward - left + ccw;

        double biggest = Math.max(1.0,
            Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br))));
        return new WheelSpeeds(fl / biggest, fr / biggest, bl / biggest, br / biggest);
    }
}
