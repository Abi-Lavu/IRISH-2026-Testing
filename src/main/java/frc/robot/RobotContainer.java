// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.ironmaple.simulation.SimulatedArena;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.Superstructure;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.drive.DriveIOTalonSRX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.transfer.Transfer;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOSim;

public class RobotContainer {
    
    public static final boolean kSimBallsEnabled = true;

    
    public static final boolean kSimFieldCollisions = true;

    private final CommandXboxController xbox =
        new CommandXboxController(OperatorConstants.kDriverControllerPort);

    // Xbox sticks are negative when pushed forward/left, so flip them.
    // WPILib wants forward, left and counterclockwise positive.
    private final Drive drive = new Drive(
       
        RobotBase.isReal() ? new DriveIOTalonSRX() : createSimDrive(),
        () -> -deadband(xbox.getLeftY()), // forward
        () -> -deadband(xbox.getLeftX()), // strafe left
        () -> -deadband(turnAxis())); // turn counterclockwise

    // Real Limelight on the robot, a fake one in simulation that "sees" the hub tags from the sim pose.
    private final Vision vision = new Vision(
        RobotBase.isReal() ? new VisionIOPhotonVision(VisionConstants.camera0Name, VisionConstants.robotToCamera0) : new VisionIOSim(drive::getSimPose));

    private final Intake intake = new Intake();
    private final Shooter shooter = new Shooter();
    private final Transfer transfer = new Transfer();

    // The Superstructure tells every mechanism what to do. Buttons only ask it for a state.
    private final Superstructure superstructure = new Superstructure(vision, intake, shooter, drive, transfer);

    public RobotContainer() {
        configureBindings();
        logCommands();
    }

    private void configureBindings() {
        
        // In sim on a Mac the unmapped controller reports LB as button 7 instead of 5.
        (RobotBase.isSimulation() ? xbox.button(kSimLeftBumperButton) : xbox.leftBumper())
            .whileTrue(drive.slowMode());

        // Press LT: intake down + rollers and transfer on, and it STAYS down. Press LT again: intake stows.
        // RT (shoot), X (aim), RB (rev-up) or Y also stow it. B (unjam) puts it back down after.
        // debounce: a trigger pressed slowly can flicker past the halfway point and toggle twice
        // (on, then straight back off). It must stay pressed 0.1 s to count.
        xbox.leftTrigger().debounce(0.1).onTrue(superstructure.toggleIntake());

        // Hold RT: shoot. Turns to face the hub, spins up, and feeds only once the hub is visible,
        // the flywheel is at speed and the robot is aimed. Drives slow. Release: everything stops.
        xbox.rightTrigger().onTrue(superstructure.setShooting()).onFalse(superstructure.setDriving());

        // Press RB: rev-up on/off (flywheel spins while driving so shots start faster).
        xbox.rightBumper().onTrue(superstructure.toggleRevUp());

        // Hold B: unjam (intake, transfer and feeder all run backwards).
        // Release: back to intaking if the intake was toggled down, otherwise back to driving.
        xbox.b().onTrue(superstructure.startUnjam()).onFalse(superstructure.endUnjam());

        // Hold X: aim only. The robot turns itself to face the hub (left stick still drives, slow).
        // Use this to tune AimConstants without shooting. Release: back to driving.
        xbox.x().onTrue(superstructure.setAiming()).onFalse(superstructure.setDriving());

        // Press Y: back to normal driving (stops everything).
        xbox.y().onTrue(superstructure.setDriving());

        // Dashboard "Manual" switch: manual RPM / feed from the dashboard (handled inside Superstructure).
    }

    /** Builds the simulated field (with the settings above), then puts the fake robot on it. */
    private static DriveIO createSimDrive() {
        SimulatedArena.overrideInstance(new PracticeFieldArena(kSimFieldCollisions, kSimBallsEnabled));
        SimulatedArena.getInstance().resetFieldForAuto(); // places the balls
        return new DriveIOSim();
    }

    /** Called from Robot.simulationPeriodic(): moves the physics forward and logs where the balls are. */
    public void simulationPeriodic() {
        SimulatedArena.getInstance().simulationPeriodic();
        Logger.recordOutput("FieldSimulation/Fuel", SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel"));
    }

    /** No autos yet: the robot sits still in autonomous. */
    public Command getAutonomousCommand() {
        return drive.driveForwardTimed(0.5, 5);
    }

    /** Logs which commands are running, so you can see button presses in AdvantageScope. */
    private static void logCommands() {
        CommandScheduler s = CommandScheduler.getInstance();
        s.onCommandInitialize(c -> Logger.recordOutput("Commands/" + c.getName(), true));
        s.onCommandFinish(c -> Logger.recordOutput("Commands/" + c.getName(), false));
        s.onCommandInterrupt(c -> Logger.recordOutput("Commands/" + c.getName(), false));
    }

    /**
     * Sim on a Mac reads the Xbox controller unmapped over Bluetooth: Axis 4 is a trigger
     * (rests at -1, made the robot spin) and the right stick X is Axis 2. The real robot's
     * Driver Station maps it normally, so getRightX() is used there.
     */
    private static final int kSimRightXAxis = 2;
    private static final int kSimLeftBumperButton = 7;

    private double turnAxis() {
        return RobotBase.isSimulation()
            ? xbox.getHID().getRawAxis(kSimRightXAxis)
            : xbox.getRightX();
    }

    private static double deadband(double value) {
        return MathUtil.applyDeadband(value, DriveConstants.Deadband);
    }
}
