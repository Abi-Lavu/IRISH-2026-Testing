// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static class DriveConstants{
    // public static final int frontLeftMotorID = 22;
     // public static final int frontRightMotorID = 10;
    // public static final int backLeftMotorID = 8;
    // public static final int backRightMotorID = 1;
    public static final int frontLeftMotorID = 22;
    public static final int frontRightMotorID = 10;
    public static final int backLeftMotorID = 8;
    public static final int backRightMotorID = 1;

    public static final boolean frontLeftInverted = false;
    public static final boolean backLeftInverted = false;
    public static final boolean backRightInverted = true;
    public static final boolean frontRightInverted = true;

    /** CHECK: the Pigeon 2.0's CAN ID, from Phoenix Tuner X. 0 is the factory default. */
    public static final int pigeonID = 0;

    public static final double Deadband = 0.1;

    /** Speed multiplier while the slow-mode button (left bumper) is held. */
    public static final double SlowModeScale = 0.4;

    /** Simulation only (DriveIOSim). Wheel spacing measured from the CAD (Top Level Assembly). */
    public static class DriveSimConstants {
      /** Front-to-back distance between wheel centers. */
      public static final double SimWheelbaseMeters = 0.54;
      /** Left-to-right distance between wheel centers. */
      public static final double SimTrackWidthMeters = 0.68;
      /** Wheel surface speed at 100% output. CIM 5330 rpm / 10.71 ToughBox Micro x 6 in wheel = about 4 m/s free, minus losses. */
      public static final double SimMaxWheelSpeedMetersPerSec = 3.5;
      /** Where the fake robot starts on the field (meters from the blue corner, facing red). */
      public static final Pose2d SimStartPose = new Pose2d(2.0, 4.0, Rotation2d.kZero);
      /** Robot weight with battery and bumpers, for the physics sim (pushing balls, hitting things). */
      public static final double SimRobotMassKg = 52.0;
      /** Outside size of the bumpers (front-to-back, side-to-side), from the robot CAD. */
      public static final double SimBumperLengthMeters = 0.98;
      public static final double SimBumperWidthMeters = 0.95;
      /** How grippy the wheels are (mecanum on carpet is roughly 0.7). Limits how hard the robot can push. */
      public static final double SimWheelGrip = 0.7;
    }
  }

  public static class IntakeConstants{
    // TEMPORARY placeholder IDs: two SPARK MAXes can't share an ID (REVLib crashes the code).
    // Replace with the real ID from REV Hardware Client when this motor is wired.
    public static final int dropdownMotor = 41;
    // TEMPORARY placeholder IDs: two SPARK MAXes can't share an ID (REVLib crashes the code).
    // Replace with the real ID from REV Hardware Client when this motor is wired.
    public static final int intakeMotor = 42;
  }

  public static class ShooterConstants{
    // TEMPORARY placeholder IDs: two SPARK MAXes can't share an ID (REVLib crashes the code).
    // Replace with the real ID from REV Hardware Client when this motor is wired.
    public static final int feederMotor = 43;
    // TEMPORARY placeholder IDs: two SPARK MAXes can't share an ID (REVLib crashes the code).
    // Replace with the real ID from REV Hardware Client when this motor is wired.
    public static final int shooterMotor = 44;

    /**
     * MEASURE: flywheel gear ratio = teeth on the MOTOR's gear / teeth on the FLYWHEEL's gear
     * (count pulley teeth the same way if it's a belt). Flywheel RPM = motor RPM x this.
     * 1.0 until measured, so the logs show motor RPM.
     */
    public static final double flywheelGearRatio = 1.0;
    /** MEASURE: feeder gear ratio, same way (teeth on motor gear / teeth on feeder wheel gear). */
    public static final double feederGearRatio = 1.0;
    /** CHECK: flip if the flywheel spins backwards (fuel should fly OUT). */
    public static final boolean flywheelInverted = false;
    /** CHECK: flip if the feeder pushes fuel away from the flywheel. */
    public static final boolean feederInverted = false;
  }
  public static class TransferConstants{
    // TEMPORARY placeholder IDs: two SPARK MAXes can't share an ID (REVLib crashes the code).
    // Replace with the real ID from REV Hardware Client when this motor is wired.
    public static final int transferMotor = 45;

    /** MEASURE: transfer gear ratio (teeth on motor gear / teeth on roller gear). */
    public static final double transferGearRatio = 1.0;
    /** CHECK: flip if the transfer moves fuel toward the intake instead of the shooter. */
    public static final boolean transferInverted = false;
  }

  /**
   * Aim assist: the robot turns itself to face the hub while RT (shoot) or X (aim only) is held.
   * The Limelight finds the hub tag, the Pigeon holds that heading. Tune with X held, no balls.
   */
  public static class AimConstants{
    /** Set false to turn aim assist off (driver turns, and shooting no longer waits to be aimed). */
    public static final boolean aimAssistEnabled = true;

    /** TUNE: turn power per degree off target. Robot wobbles back and forth = lower it, too lazy = raise it. */
    public static final double kP = 0.012;
    /** TUNE: slows the turn as it gets close, stops wobble. Leave 0 unless kP alone wobbles. */
    public static final double kD = 0.0;
    /** TUNE: smallest turn power that actually moves the robot (CIMs on carpet stall below this). */
    public static final double minTurnPower = 0.05;
    /** TUNE: fastest it will turn by itself (0 to 1). */
    public static final double maxTurnPower = 0.5;

    /** TUNE: within this many degrees of the hub counts as "aimed" and shooting is allowed. */
    public static final double aimToleranceDegrees = 3.0;
    /** TUNE: only shoot while turning slower than this (degrees per second), so shots aren't flung sideways. */
    public static final double maxYawRateToShootDegPerSec = 20.0;
    /**
     * TUNE: if shots always land to one side, add this many degrees to aim more LEFT
     * (negative = more right). Use after the camera position in VisionConstants is measured.
     */
    public static final double aimOffsetDegrees = 0.0;
  }

  /** Shooting decisions used by the Superstructure. */
  public static class ShotConstants{
    /** TUNE: flywheel RPM used when the camera can't see the hub (and until the lookup table is filled). */
    public static final double fallbackRPM = 3000.0;
    /** TUNE: how close (flywheel RPM) to the target counts as "at speed" and allows feeding. */
    public static final double atVelocityToleranceRPM = 100.0;
  }
}
