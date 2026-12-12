// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.UsbCamera;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.DriverCameraConstants;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * LoggedRobot instead of TimedRobot so AdvantageKit can log everything.
 * Logs go out over NetworkTables: open AdvantageScope on the Driver Station laptop to see them.
 */
public class Robot extends LoggedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;

  public Robot() {
    Logger.recordMetadata("Project", "IRISH-2026-Testing");
    Logger.addDataReceiver(new NT4Publisher());
    Logger.start();

    m_robotContainer = new RobotContainer();

    // Driver camera (Logitech USB on the roboRIO). Real robot only, so sim doesn't grab the Mac's webcam.
    if (RobotBase.isReal()) {
      UsbCamera driverCam =
          CameraServer.startAutomaticCapture(DriverCameraConstants.name, DriverCameraConstants.usbPort);
      driverCam.setResolution(DriverCameraConstants.width, DriverCameraConstants.height);
      driverCam.setFPS(DriverCameraConstants.fps);
    }
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  /** Runs only in simulation: steps the physics (robot, balls, field) and logs the balls. */
  @Override
  public void simulationPeriodic() {
    m_robotContainer.simulationPeriodic();
  }

  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void teleopInit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }
}
