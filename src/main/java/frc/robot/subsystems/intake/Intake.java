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
 * <p>2026-12-12: THE INTAKE STARTS DOWN AND NEVER GOES UP. Put it down by hand before the match.
 * The dropdown motor never lifts it: it sits in brake mode, and while the robot is enabled it gives
 * a small push DOWN (HOLD_DOWN_VOLTS) so a hit can't knock it up. Only the rollers turn on and off.
 * Positive voltage = intake moves DOWN.
 */
public class Intake extends SubsystemBase {
    // ---------------------------- Tuning values ----------------------------
    /**
     * Small constant push down on the dropdown while enabled, so a hit can't knock the intake up.
     * Keep it small: the motor is stalled against the floor the whole time. 0 = no push (brake mode only).
     */
    private static final double HOLD_DOWN_VOLTS = 0.5;

    /** Roller voltage when intaking. Reverse uses the negative. */
    private static final double ROLLER_VOLTS = 8.0;

    /** Dropdown NEO is on a small (30 A) PDP channel. */
    private static final int DROPDOWN_CURRENT_LIMIT = 25;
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
        /** Rollers off, intake held down. (Called STOW so Superstructure doesn't change, but it stays DOWN.) */
        STOW,
        /** Rollers pulling in, intake held down. */
        INTAKE,
        /** Rollers pushing out (unjam), intake held down. */
        REVERSE
    }

    public WantedState wantedState = WantedState.IDLE;
    public CurrentState currentState = CurrentState.IDLE;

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
        /** Always true: the intake starts down and stays down. Logged for the dashboard's intake box. */
        public boolean isDown = true;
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

        // The intake starts DOWN, so down is zero. Only logged, nothing uses it.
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
                dropdownMotor.setVoltage(HOLD_DOWN_VOLTS);
                intakeMotor.setVoltage(0);
                break;
            case INTAKE:
                dropdownMotor.setVoltage(HOLD_DOWN_VOLTS);
                intakeMotor.setVoltage(ROLLER_VOLTS);
                break;
            case REVERSE:
                dropdownMotor.setVoltage(HOLD_DOWN_VOLTS);
                intakeMotor.setVoltage(-ROLLER_VOLTS);
                break;
        }
    }

    public void requestIdle() {
        wantedState = WantedState.IDLE;
    }

    /** Rollers off. The intake stays DOWN (it never goes up). */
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
