package frc.robot.subsystems;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants.AimConstants;
import frc.robot.Constants.ShotConstants;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.transfer.Transfer;
import frc.robot.util.LookUpTable;


public class Superstructure extends SubsystemBase {

    public enum SuperstructureWantedState {
        IDLE,
        DRIVING,
        INTAKING,
        REVERSE_INTAKE,
        REVUP,
        AIMING,
        PRE_SHOOT,
        SHOOTING,
        DASHBOARD
    }

    public enum SuperstructureCurrentState {
        IDLE,
        DRIVING,
        INTAKING,
        REVERSE_INTAKE,
        REVUP,
        AIMING,
        PRE_SHOOT,
        SHOOTING,
        DASHBOARD
    }

    private final Vision vision;
    private final Intake intake;
    private final Shooter shooter;
    private final Drive drive;
    private final Transfer transfer;

    public SuperstructureWantedState wantedState = SuperstructureWantedState.DRIVING;
    public SuperstructureCurrentState currentState = SuperstructureCurrentState.DRIVING;
    private SuperstructureCurrentState previousCurrentState = SuperstructureCurrentState.DRIVING;

    // Dashboard manual mode (RebuiltDashboard publishes these). "Spindexer" on the dashboard = our feeder + transfer.
    private final BooleanSubscriber dashboardManualSub =
        NetworkTableInstance.getDefault().getBooleanTopic("/Dashboard/Manual").subscribe(false);
    private final DoubleSubscriber dashboardRpmSub =
        NetworkTableInstance.getDefault().getDoubleTopic("/Dashboard/ShooterTargetRPM").subscribe(ShotConstants.fallbackRPM);
    private final BooleanSubscriber dashboardFeedSub =
        NetworkTableInstance.getDefault().getBooleanTopic("/Dashboard/Spindexer").subscribe(false);
    private final BooleanSubscriber dashboardReverseSub =
        NetworkTableInstance.getDefault().getBooleanTopic("/Dashboard/SpindexerReverse").subscribe(false);
    private boolean lastDashboardManual = false;

    @AutoLog
    public static class SuperstructureInputs {
        public String currentState = "IDLE";
        public String wantedState = "IDLE";
        public double targetDistanceMeters = 0.0;
        public boolean hubVisible = false;
        /** Aim assist: can it aim (on + gyro working), is it aimed, and the hub's angle from the robot's front (+ = left). */
        public boolean canAim = false;
        public boolean isAimed = false;
        public boolean aimTagVisible = false;
        public double hubAngleDegrees = 0.0;
        /** The RPM the shooter is being asked for, and where it came from (LOOKUP_TABLE or FALLBACK). */
        public double shotRPM = 0.0;
        public String shotRPMSource = "FALLBACK";
        public boolean shooterAtVelocity = false;
        public boolean dashboardManual = false;
        public double dashboardRPM = 0.0;
        public boolean dashboardFeed = false;
        public boolean dashboardReverse = false;
    }

    private final SuperstructureInputsAutoLogged superstructureInputs = new SuperstructureInputsAutoLogged();

    public Superstructure(Vision vision, Intake intake, Shooter shooter, Drive drive, Transfer transfer) {
        this.vision = vision;
        this.intake = intake;
        this.shooter = shooter;
        this.drive = drive;
        this.transfer = transfer;
    }

    @Override
    public void periodic() {
        updateInputs();
        Logger.processInputs("Superstructure", superstructureInputs);
        updateDashboardControls();
        handleStates();
        applyStates();
        previousCurrentState = currentState;
    }

    private void updateInputs() {
        superstructureInputs.currentState = currentState.toString();
        superstructureInputs.wantedState = wantedState.toString();
        superstructureInputs.hubVisible = vision.hasHubTarget();
        superstructureInputs.targetDistanceMeters = vision.getHubDistanceMeters().orElse(0.0);
        superstructureInputs.canAim = drive.canAim();
        superstructureInputs.isAimed = drive.isAimed();
        superstructureInputs.aimTagVisible = vision.getAimTagTxDegrees().isPresent();
        superstructureInputs.hubAngleDegrees = getHubAngleDegrees();
        superstructureInputs.shotRPM = getShotRPM();
        superstructureInputs.shotRPMSource = superstructureInputs.hubVisible ? "LOOKUP_TABLE" : "FALLBACK";
        superstructureInputs.shooterAtVelocity = shooter.isAtVelocity();
        superstructureInputs.dashboardManual = dashboardManualSub.get();
        superstructureInputs.dashboardRPM = dashboardRpmSub.get();
        superstructureInputs.dashboardFeed = dashboardFeedSub.get();
        superstructureInputs.dashboardReverse = dashboardReverseSub.get();
    }

    /** Flipping "Manual" on the dashboard switches to DASHBOARD mode; flipping it off goes back to DRIVING. */
    private void updateDashboardControls() {
        boolean manual = superstructureInputs.dashboardManual;
        if (manual && !lastDashboardManual) {
            requestDashboard();
        } else if (!manual && lastDashboardManual) {
            requestDriving();
        }
        lastDashboardManual = manual;
    }

    private void handleStates() {
        switch (wantedState) {
            case IDLE:
                currentState = SuperstructureCurrentState.IDLE;
                break;
            case DRIVING:
                currentState = SuperstructureCurrentState.DRIVING;
                break;
            case INTAKING:
                currentState = SuperstructureCurrentState.INTAKING;
                break;
            case REVERSE_INTAKE:
                currentState = SuperstructureCurrentState.REVERSE_INTAKE;
                break;
            case REVUP:
                currentState = SuperstructureCurrentState.REVUP;
                break;
            case AIMING:
                currentState = SuperstructureCurrentState.AIMING;
                break;
            case PRE_SHOOT:
                currentState = SuperstructureCurrentState.PRE_SHOOT;
                break;
            case SHOOTING:
                // Only feed when the camera sees the hub AND the flywheel is at speed AND the robot
                // is aimed (if aim assist is off or the gyro is unplugged, the driver aims instead).
                // Once shooting, keep going while the hub is visible, even though each ball
                // drops the RPM for a moment (otherwise the feeder would stutter).
                boolean aimedEnough = !drive.canAim() || drive.isAimed();
                if (superstructureInputs.hubVisible
                        && ((shooter.isAtVelocity() && aimedEnough)
                            || currentState == SuperstructureCurrentState.SHOOTING)) {
                    currentState = SuperstructureCurrentState.SHOOTING;
                } else {
                    currentState = SuperstructureCurrentState.PRE_SHOOT;
                }
                break;
            case DASHBOARD:
                currentState = SuperstructureCurrentState.DASHBOARD;
                break;
        }
        if (currentState != previousCurrentState) {
            Logger.recordOutput("Superstructure/LastStateChange", previousCurrentState + " -> " + currentState);
        }
    }

    private void applyStates() {
        switch (currentState) {
            case IDLE:
                // Everything off, nothing moves.
                intake.requestIdle();
                transfer.requestOff();
                shooter.setOff();
                drive.setForceSlow(false);
                drive.clearAim();
                break;
            case DRIVING:
                intake.requestStow();
                transfer.requestOff();
                shooter.setOff();
                drive.setForceSlow(false);
                drive.clearAim();
                break;
            case INTAKING:
                // CHECK: transfer runs so fuel moves toward the feeder. Feeder is off, so fuel stops there.
                intake.requestIntake();
                transfer.requestForward();
                shooter.setOff();
                drive.setForceSlow(false);
                drive.clearAim();
                break;
            case REVERSE_INTAKE:
                // Unjam: whole path runs backwards.
                intake.requestReverse();
                transfer.requestReverse();
                shooter.reverse();
                drive.setForceSlow(false);
                drive.clearAim();
                break;
            case REVUP:
                // Flywheel spins while driving so shooting starts faster.
                intake.requestStow();
                transfer.requestOff();
                shooter.spinUp(getShotRPM());
                drive.setForceSlow(false);
                drive.clearAim();
                break;
            case AIMING:
                // Hold X: only turn to face the hub (for tuning aim assist without shooting).
                intake.requestStow();
                transfer.requestOff();
                shooter.setOff();
                drive.setForceSlow(true);
                updateAim();
                break;
            case PRE_SHOOT:
                // Getting ready: flywheel to speed, nothing fed yet, drive slow.
                intake.requestStow();
                transfer.requestOff();
                shooter.spinUp(getShotRPM());
                drive.setForceSlow(true);
                updateAim();
                break;
            case SHOOTING:
                intake.requestStow();
                transfer.requestForward();
                shooter.feed(getShotRPM());
                drive.setForceSlow(true);
                updateAim();
                break;
            case DASHBOARD:
                // Manual mode: RPM and feed come from the dashboard.
                intake.requestStow();
                if (superstructureInputs.dashboardReverse) {
                    transfer.requestReverse();
                } else if (superstructureInputs.dashboardFeed) {
                    transfer.requestForward();
                } else {
                    transfer.requestOff();
                }
                shooter.dashboard(superstructureInputs.dashboardRPM,
                    superstructureInputs.dashboardFeed, superstructureInputs.dashboardReverse);
                drive.setForceSlow(false);
                drive.clearAim();
                break;
        }
    }

    /**
     * Aim assist: when the camera sees the middle hub tag, tell Drive which gyro heading faces the hub.
     * When the tag isn't seen for a moment, Drive keeps turning to the last heading it was given.
     */
    private void updateAim() {
        if (!drive.canAim()) {
            drive.clearAim();
            return;
        }
        if (vision.getAimTagTxDegrees().isPresent()) {
            drive.setAimHeading(drive.getYawDegrees() + getHubAngleDegrees() + AimConstants.aimOffsetDegrees);
        }
    }

    /**
     * Angle from the robot's front to the middle hub tag (+ = hub is to the left), 0 when not seen.
     * Uses where the camera sits on the robot (VisionConstants), so an off-center camera still aims
     * the robot's center (where the shooter is) at the hub.
     */
    private double getHubAngleDegrees() {
        if (vision.getAimTagTxDegrees().isEmpty() || vision.getAimTagDistanceMeters().isEmpty()) {
            return 0.0;
        }
        // Limelight tx is + to the RIGHT, WPILib angles are + to the LEFT, so flip it.
        Translation2d cameraToTag = new Translation2d(
                vision.getAimTagDistanceMeters().getAsDouble(),
                Rotation2d.fromDegrees(-vision.getAimTagTxDegrees().getAsDouble()))
            .rotateBy(Rotation2d.fromDegrees(VisionConstants.cameraYawDegrees));
        Translation2d robotToTag = cameraToTag.plus(
            new Translation2d(VisionConstants.cameraForwardMeters, VisionConstants.cameraLeftMeters));
        return robotToTag.getAngle().getDegrees();
    }

    /** RPM from the lookup table when the camera sees the hub, otherwise the fallback RPM. */
    private double getShotRPM() {
        if (vision.hasHubTarget() && vision.getHubDistanceMeters().isPresent()) {
            return LookUpTable.getRPM(vision.getHubDistanceMeters().getAsDouble());
        }
        return ShotConstants.fallbackRPM;
    }

    public SuperstructureCurrentState getCurrentState() {
        return currentState;
    }

    public void requestIdle() {
        wantedState = SuperstructureWantedState.IDLE;
    }

    public void requestDriving() {
        wantedState = SuperstructureWantedState.DRIVING;
    }

    public void requestIntake() {
        wantedState = SuperstructureWantedState.INTAKING;
    }

    public void requestDashboard() {
        wantedState = SuperstructureWantedState.DASHBOARD;
    }

    public void requestShooting() {
        wantedState = SuperstructureWantedState.SHOOTING;
    }

    public void requestRevUp() {
        wantedState = SuperstructureWantedState.REVUP;
    }
    public void requestAiming() {
        wantedState = SuperstructureWantedState.AIMING;
    }
    public void requestPreShoot() {
        wantedState = SuperstructureWantedState.PRE_SHOOT;
    }
    public void requestReverseIntake(){
        wantedState = SuperstructureWantedState.REVERSE_INTAKE;
    }

    public Command setIdle() {
        return Commands.runOnce(() -> {
            requestIdle();
        });
    }

    public Command setDriving() {
        return Commands.runOnce(() -> {
            requestDriving();
        });
    }

    public Command setIntake() {
        return Commands.runOnce(() -> {
            requestIntake();
        });
    }

    public Command setDashboard() {
        return Commands.runOnce(() -> {
            requestDashboard();
        });
    }

    public Command setShooting() {
        return Commands.runOnce(() -> {
            requestShooting();
        });
    }

    public Command setRevUp() {
        return Commands.runOnce(() -> {
            requestRevUp();
        });
    }
    public Command setAiming() {
        return Commands.runOnce(() -> {
            requestAiming();
        });
    }
    public Command setPreShoot() {
        return Commands.runOnce(() -> {
            requestPreShoot();
        });
    }
    public Command setReverseIntake() {
        return Commands.runOnce(() -> {
            requestReverseIntake();
        });
    }

    /** LT: rollers on (intaking), or rollers off if already intaking. The intake itself always stays down. */
    public Command toggleIntake() {
        return Commands.runOnce(() -> {
            if (wantedState == SuperstructureWantedState.INTAKING) {
                requestDriving();
            } else {
                requestIntake();
            }
        });
    }

    // Remembers if the intake was toggled down when B (unjam) was pressed, so it goes back down after.
    private boolean intakingBeforeUnjam = false;

    /** Hold B: unjam. */
    public Command startUnjam() {
        return Commands.runOnce(() -> {
            intakingBeforeUnjam = wantedState == SuperstructureWantedState.INTAKING;
            requestReverseIntake();
        });
    }

    /** Release B: back to intaking if it was intaking before, otherwise back to driving. */
    public Command endUnjam() {
        return Commands.runOnce(() -> {
            if (intakingBeforeUnjam) {
                requestIntake();
            } else {
                requestDriving();
            }
        });
    }

    /** RB: rev-up on, or back to driving if it's already on. */
    public Command toggleRevUp() {
        return Commands.runOnce(() -> {
            if (wantedState == SuperstructureWantedState.REVUP) {
                requestDriving();
            } else {
                requestRevUp();
            }
        });
    }
}
