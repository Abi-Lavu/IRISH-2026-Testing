package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.ShotConstants;

/**
 * Shooter: a flywheel NEO that throws the fuel, and a feeder NEO that pushes fuel into the flywheel.
 *
 * <p>This file only runs motors. The Superstructure decides the RPM and WHEN to feed
 * (it checks the hub is visible and the flywheel is at speed first).
 *
 * <p>All RPMs here are FLYWHEEL RPM (motor RPM x ShooterConstants.flywheelGearRatio).
 */
public class Shooter extends SubsystemBase {
    // ---------------------------- Tuning values (all placeholders, test on the robot) ----------------------------
    /** NEO top speed with no load, from REV's spec sheet. Only used for the kV starting guess below. */
    private static final double NEO_FREE_SPEED_RPM = 5676.0;

    /**
     * TUNE: volts per flywheel RPM. This is the main thing that makes the flywheel hold speed.
     * Starting guess = 12 V / top speed. How to tune: set FLYWHEEL_P to 0, ask for 3000 RPM, and
     * nudge kV until Shooter/ShooterRPM settles right at Shooter/TargetRPM.
     */
    private static final double FLYWHEEL_KV = 12.0 / (NEO_FREE_SPEED_RPM * ShooterConstants.flywheelGearRatio);
    /** TUNE: extra volts per RPM of error, to recover faster after each ball. Add a little AFTER kV is right. */
    private static final double FLYWHEEL_P = 0.0;

    /** TUNE: feeder voltage when feeding. Reverse uses the negative. */
    private static final double FEEDER_VOLTS = 8.0;

    /** Current limits (amps). Both NEOs are on 40 A PDP channels. */
    private static final int FLYWHEEL_CURRENT_LIMIT = 40;
    private static final int FEEDER_CURRENT_LIMIT = 40;
    // -------------------------------------------------------------------------------------------------------------

    private final SparkMax flywheelMotor = new SparkMax(ShooterConstants.shooterMotor, MotorType.kBrushless);
    private final SparkMax feederMotor = new SparkMax(ShooterConstants.feederMotor, MotorType.kBrushless);
    private final RelativeEncoder flywheelEncoder = flywheelMotor.getEncoder();
    private final RelativeEncoder feederEncoder = feederMotor.getEncoder();
    private final PIDController flywheelPid = new PIDController(FLYWHEEL_P, 0.0, 0.0);

    public enum WantedState {
        OFF,
        SPIN_UP,
        FEED,
        REVERSE,
        DASHBOARD
    }

    public enum CurrentState {
        OFF,
        SPIN_UP,
        FEED,
        REVERSE,
        DASHBOARD
    }

    public WantedState wantedState = WantedState.OFF;
    public CurrentState currentState = CurrentState.OFF;

    private double targetRPM = 0.0;
    private boolean dashboardFeed = false;
    private boolean dashboardReverse = false;

    @AutoLog
    public static class ShooterInputs {
        /** Dashboard reads Shooter/ShooterRPM and Shooter/TargetRPM, so keep these names. */
        public double ShooterRPM = 0.0;
        public double TargetRPM = 0.0;
        public boolean atVelocity = false;
        public double flywheelVolts = 0.0;
        public double flywheelAmps = 0.0;
        public double flywheelTempC = 0.0;
        public double feederRPM = 0.0;
        public double feederVolts = 0.0;
        public double feederAmps = 0.0;
        public double feederTempC = 0.0;
        public String currentState = "OFF";
        public String wantedState = "OFF";
    }

    private final ShooterInputsAutoLogged inputs = new ShooterInputsAutoLogged();

    public Shooter() {
        // Flywheel coasts down on its own (braking a heavy flywheel is hard on the motor).
        SparkMaxConfig flywheelConfig = new SparkMaxConfig();
        flywheelConfig.idleMode(IdleMode.kCoast)
            .smartCurrentLimit(FLYWHEEL_CURRENT_LIMIT)
            .inverted(ShooterConstants.flywheelInverted);
        // The encoder reports flywheel RPM instead of motor RPM.
        flywheelConfig.encoder.velocityConversionFactor(ShooterConstants.flywheelGearRatio);
        flywheelMotor.configure(flywheelConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        // Feeder brakes so fuel doesn't roll into the flywheel when it stops.
        SparkMaxConfig feederConfig = new SparkMaxConfig();
        feederConfig.idleMode(IdleMode.kBrake)
            .smartCurrentLimit(FEEDER_CURRENT_LIMIT)
            .inverted(ShooterConstants.feederInverted);
        feederConfig.encoder.velocityConversionFactor(ShooterConstants.feederGearRatio);
        feederMotor.configure(feederConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public CurrentState getShooterCurrentState() {
        return currentState;
    }

    @Override
    public void periodic() {
        updateInputs();
        Logger.processInputs("Shooter", inputs);
        handleStates();
        applyStates();
    }

    private void updateInputs() {
        inputs.ShooterRPM = flywheelEncoder.getVelocity();
        inputs.TargetRPM = targetRPM;
        inputs.atVelocity = isAtVelocity();
        inputs.flywheelVolts = flywheelMotor.getAppliedOutput() * flywheelMotor.getBusVoltage();
        inputs.flywheelAmps = flywheelMotor.getOutputCurrent();
        inputs.flywheelTempC = flywheelMotor.getMotorTemperature();
        inputs.feederRPM = feederEncoder.getVelocity();
        inputs.feederVolts = feederMotor.getAppliedOutput() * feederMotor.getBusVoltage();
        inputs.feederAmps = feederMotor.getOutputCurrent();
        inputs.feederTempC = feederMotor.getMotorTemperature();
        inputs.currentState = currentState.toString();
        inputs.wantedState = wantedState.toString();
    }

    private void handleStates() {
        switch (wantedState) {
            case OFF:
                currentState = CurrentState.OFF;
                break;
            case SPIN_UP:
                currentState = CurrentState.SPIN_UP;
                break;
            case FEED:
                currentState = CurrentState.FEED;
                break;
            case REVERSE:
                currentState = CurrentState.REVERSE;
                break;
            case DASHBOARD:
                currentState = CurrentState.DASHBOARD;
                break;
        }
    }

    private void applyStates() {
        switch (currentState) {
            case OFF:
                flywheelMotor.setVoltage(0);
                feederMotor.setVoltage(0);
                break;
            case SPIN_UP:
                runFlywheel();
                feederMotor.setVoltage(0);
                break;
            case FEED:
                runFlywheel();
                feederMotor.setVoltage(FEEDER_VOLTS);
                break;
            case REVERSE:
                // Unjam: feeder pushes fuel back out, flywheel off.
                flywheelMotor.setVoltage(0);
                feederMotor.setVoltage(-FEEDER_VOLTS);
                break;
            case DASHBOARD:
                runFlywheel();
                if (dashboardReverse) {
                    feederMotor.setVoltage(-FEEDER_VOLTS);
                } else if (dashboardFeed) {
                    feederMotor.setVoltage(FEEDER_VOLTS);
                } else {
                    feederMotor.setVoltage(0);
                }
                break;
        }
    }

    /** Volts = kV x target (what it takes to hold that speed) + P x error (catch up after a ball). */
    private void runFlywheel() {
        if (targetRPM <= 0) {
            flywheelMotor.setVoltage(0);
            return;
        }
        double volts = FLYWHEEL_KV * targetRPM + flywheelPid.calculate(inputs.ShooterRPM, targetRPM);
        flywheelMotor.setVoltage(MathUtil.clamp(volts, 0.0, 12.0)); // never drive the flywheel backwards
    }

    /** True when the flywheel is within ShotConstants.atVelocityToleranceRPM of the target. */
    public boolean isAtVelocity() {
        return targetRPM > 0 && Math.abs(inputs.ShooterRPM - targetRPM) <= ShotConstants.atVelocityToleranceRPM;
    }

    public double getRPM() {
        return inputs.ShooterRPM;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    // ---------------- Called by the Superstructure ----------------

    public void setOff() {
        targetRPM = 0.0;
        wantedState = WantedState.OFF;
    }

    /** Flywheel to this RPM, feeder off. */
    public void spinUp(double rpm) {
        targetRPM = rpm;
        wantedState = WantedState.SPIN_UP;
    }

    /** Flywheel to this RPM AND feeder on. The Superstructure only calls this once it's safe to shoot. */
    public void feed(double rpm) {
        targetRPM = rpm;
        wantedState = WantedState.FEED;
    }

    /** Feeder backwards to unjam, flywheel off. */
    public void reverse() {
        targetRPM = 0.0;
        wantedState = WantedState.REVERSE;
    }

    /** Manual control from the dashboard: any RPM, feeder forward/back by hand. */
    public void dashboard(double rpm, boolean feed, boolean reverse) {
        targetRPM = rpm;
        dashboardFeed = feed;
        dashboardReverse = reverse;
        wantedState = WantedState.DASHBOARD;
    }
}
