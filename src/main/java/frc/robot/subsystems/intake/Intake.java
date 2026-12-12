package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.SparkUtil;
import frc.robot.Constants.IntakeConstants;

/**
 * Intake: a dropdown NEO (the arm) and a roller NEO that pulls fuel in.
 *
 * <p>2026-12-12 (mentor's plan): THE INTAKE STARTS STOWED (UP, on its top hard stop).
 * The first LT press drops it: from then on the dropdown gets a constant low push DOWN
 * (DROPDOWN_PUSH_VOLTS) for the rest of the match, even after it hits the bottom hard stop.
 * No PID, no position check. It never goes back up (until the robot code restarts).
 * After that, LT only turns the rollers on and off. Positive voltage = intake moves DOWN.
 */
public class Intake extends SubsystemBase {
    // ---------------------------- Tuning values ----------------------------
    /**
     * Constant push DOWN on the dropdown once it has been dropped. The motor is stalled against the
     * bottom hard stop all match, so keep it low. The dropdown is geared 105:1, so even a little
     * motor push is a lot of force at the arm. Raise it a little if hits knock the intake up.
     */
    private static final double DROPDOWN_PUSH_VOLTS = 1.0;
    /** Roller voltage when intaking. Reverse uses the negative. */
    private static final double ROLLER_VOLTS = 8.0;

    /**
     * Max amps for the dropdown NEO. Low on purpose: it's stalled all match, and this caps the heat.
     * 105:1 gearing means 5 A is still plenty at the arm. If it can't swing the intake down, raise to 10.
     */
    private static final int DROPDOWN_CURRENT_LIMIT = 5;
    private static final int ROLLER_CURRENT_LIMIT = 40;
    /** Checked 2026-12-12: pushing the intake down read negative, so flipped. */
    private static final boolean DROPDOWN_INVERTED = true;
    private static final boolean ROLLER_INVERTED = false;
    // ------------------------------------------------------------------------

    private final SparkMax dropdownMotor = new SparkMax(IntakeConstants.dropdownMotor, MotorType.kBrushless);
    private final SparkMax intakeMotor = new SparkMax(IntakeConstants.intakeMotor, MotorType.kBrushless);
    private final RelativeEncoder dropdownEncoder = dropdownMotor.getEncoder();

    public enum WantedState {
        IDLE,
        STOW,
        INTAKE,
        REVERSE
    }

    public enum CurrentState {
        /** Robot idle/disabled: everything off. */
        IDLE,
        /** Rollers off. Intake stays up until the first LT press, then stays pushed down. */
        STOW,
        /** Rollers pulling in, intake pushed down. */
        INTAKE,
        /** Rollers pushing out (unjam). Intake pushed down if it has been dropped. */
        REVERSE
    }

    public WantedState wantedState = WantedState.IDLE;
    public CurrentState currentState = CurrentState.IDLE;
    /** True after the first LT press. From then on the dropdown is pushed down all match. */
    private boolean dropped = false;

    @AutoLog
    public static class IntakeInputs {
        public double dropdownPosition = 0.0;
        public double dropdownVolts = 0.0;
        public double dropdownAmps = 0.0;
        public double dropdownTempC = 0.0;
        public double rollerVelocityRPM = 0.0;
        public double rollerVolts = 0.0;
        public double rollerAmps = 0.0;
        public double rollerTempC = 0.0;
        /** isDown = it has been dropped; isStowed = not dropped yet (it starts up). For the dashboard. */
        public boolean isDown = false;
        public boolean isStowed = true;
        public String currentState = "IDLE";
        public String wantedState = "IDLE";
    }

    private final IntakeInputsAutoLogged inputs = new IntakeInputsAutoLogged();

    public Intake() {
        SparkMaxConfig dropdownConfig = new SparkMaxConfig();
        dropdownConfig.idleMode(IdleMode.kBrake).smartCurrentLimit(DROPDOWN_CURRENT_LIMIT).inverted(DROPDOWN_INVERTED);
        SparkUtil.configureSafely(dropdownMotor, dropdownConfig, "intake dropdown");

        SparkMaxConfig rollerConfig = new SparkMaxConfig();
        rollerConfig.idleMode(IdleMode.kCoast).smartCurrentLimit(ROLLER_CURRENT_LIMIT).inverted(ROLLER_INVERTED);
        SparkUtil.configureSafely(intakeMotor, rollerConfig, "intake roller");

        // The intake starts stowed (up), so up is zero. Only logged, nothing uses it.
        dropdownEncoder.setPosition(0.0);
    }

    public CurrentState getIntakeCurrentState() {
        return currentState;
    }

    @Override
    public void periodic() {
        updateInputs();
        Logger.processInputs("Intake", inputs);
        handleStates();
        applyStates();
    }

    private void updateInputs() {
        inputs.dropdownPosition = dropdownEncoder.getPosition();
        inputs.dropdownVolts = dropdownMotor.getAppliedOutput() * dropdownMotor.getBusVoltage();
        inputs.dropdownAmps = dropdownMotor.getOutputCurrent();
        inputs.dropdownTempC = dropdownMotor.getMotorTemperature();
        inputs.rollerVelocityRPM = intakeMotor.getEncoder().getVelocity();
        inputs.rollerVolts = intakeMotor.getAppliedOutput() * intakeMotor.getBusVoltage();
        inputs.rollerAmps = intakeMotor.getOutputCurrent();
        inputs.rollerTempC = intakeMotor.getMotorTemperature();
        inputs.isDown = dropped;
        inputs.isStowed = !dropped;
        inputs.currentState = currentState.toString();
        inputs.wantedState = wantedState.toString();
    }

    private void handleStates() {
        switch (wantedState) {
            case IDLE:
                currentState = CurrentState.IDLE;
                break;
            case STOW:
                currentState = CurrentState.STOW;
                break;
            case INTAKE:
                dropped = true; // first LT press: drop it, and keep it down for good
                currentState = CurrentState.INTAKE;
                break;
            case REVERSE:
                currentState = CurrentState.REVERSE;
                break;
        }
    }

    private void applyStates() {
        switch (currentState) {
            case IDLE:
                dropdownMotor.setVoltage(0);
                intakeMotor.setVoltage(0);
                break;
            case STOW:
                dropdownMotor.setVoltage(dropdownVolts());
                intakeMotor.setVoltage(0);
                break;
            case INTAKE:
                dropdownMotor.setVoltage(dropdownVolts());
                intakeMotor.setVoltage(ROLLER_VOLTS);
                break;
            case REVERSE:
                dropdownMotor.setVoltage(dropdownVolts());
                intakeMotor.setVoltage(-ROLLER_VOLTS);
                break;
        }
    }

    /** 0 V (resting on the top hard stop) until dropped, then a constant low push down. Never lifts. */
    private double dropdownVolts() {
        return dropped ? DROPDOWN_PUSH_VOLTS : 0.0;
    }

    public void requestIdle() {
        wantedState = WantedState.IDLE;
    }

    /** Rollers off. Once dropped, the intake stays down (it never goes back up). */
    public void requestStow() {
        wantedState = WantedState.STOW;
    }

    public void requestIntake() {
        wantedState = WantedState.INTAKE;
    }

    public void requestReverse() {
        wantedState = WantedState.REVERSE;
    }
}
