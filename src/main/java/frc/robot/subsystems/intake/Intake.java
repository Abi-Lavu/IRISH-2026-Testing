package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.SparkUtil;
import frc.robot.Constants.IntakeConstants;

/**
 * Intake: a dropdown NEO that swings the intake down/up, and a roller NEO that pulls fuel in.
 *
 * <p>The dropdown's position is read from the NEO's built-in encoder, in MOTOR rotations.
 * It's zeroed when the robot code starts, so THE INTAKE MUST BE STOWED (all the way up) WHEN
 * THE ROBOT IS TURNED ON. Positive voltage = intake moves DOWN (flip DROPDOWN_INVERTED if not).
 */
public class Intake extends SubsystemBase {
    // ---------------------------- Tuning values (all placeholders, test on the robot) ----------------------------
    /** Dropdown position (motor rotations) when the intake is all the way down. Read it from Intake/DropdownPosition. */
    // TEMPORARY TEST (2026-12-12): set far past the real bottom so the intake creeps all the way
    // down to its hard stop. Read Intake/dropdownPosition there, then put that number here.
    private static final double DOWN_POSITION = 100.0;
    /** Dropdown position when stowed. 0 because the encoder is zeroed with the intake stowed. */
    private static final double STOW_POSITION = 0.0;
    /** Close enough to a position to count as "there", in motor rotations. */
    private static final double POSITION_TOLERANCE = 0.5;

    /** Dropdown PID (volts per motor rotation of error). P only to start; leave I and D at 0 unless it needs them. */
    private static final double DROPDOWN_P = 1.0;
    private static final double DROPDOWN_I = 0.0;
    private static final double DROPDOWN_D = 0.0;
    /** Most voltage the PID can give the dropdown, so it doesn't slam. */
    // TEMPORARY TEST: 1.5 V so it moves slowly for the down-position test. Put back to 4.0 after.
    private static final double MAX_DROPDOWN_VOLTS = 1.5;
    /** Small constant push down while the intake is down, so a hit can't knock it up. */
    private static final double HOLD_DOWN_VOLTS = 1.0;

    /** Roller voltage when intaking. Reverse uses the negative. */
    private static final double ROLLER_VOLTS = 8.0;

    /** Dropdown NEO is on a small (30 A) PDP channel. */
    private static final int DROPDOWN_CURRENT_LIMIT = 25;
    private static final int ROLLER_CURRENT_LIMIT = 40;
    /** Checked 2026-12-12: pushing the intake down read negative, so flipped. */
    private static final boolean DROPDOWN_INVERTED = true;
    private static final boolean ROLLER_INVERTED = false;
    // -------------------------------------------------------------------------------------------------------------

    private final SparkMax dropdownMotor = new SparkMax(IntakeConstants.dropdownMotor, MotorType.kBrushless);
    private final SparkMax intakeMotor = new SparkMax(IntakeConstants.intakeMotor, MotorType.kBrushless);
    private final RelativeEncoder dropdownEncoder = dropdownMotor.getEncoder();
    private final PIDController dropdownPid = new PIDController(DROPDOWN_P, DROPDOWN_I, DROPDOWN_D);

    public enum WantedState {
        IDLE,
        STOW,
        INTAKE,
        INTAKE_HOLD_DOWN,
        REVERSE
    }

    public enum CurrentState {
        IDLE,
        STOW,
        INTAKE,
        INTAKE_HOLD_DOWN,
        REVERSE
    }

    public WantedState wantedState = WantedState.IDLE;
    public CurrentState currentState = CurrentState.IDLE;
    private CurrentState lastState = CurrentState.IDLE;

    @AutoLog
    public static class IntakeInputs {
        public double dropdownPosition = 0.0;
        public double dropdownVelocityRPM = 0.0;
        public double dropdownVolts = 0.0;
        public double dropdownAmps = 0.0;
        public double dropdownTempC = 0.0;
        public double rollerVelocityRPM = 0.0;
        public double rollerVolts = 0.0;
        public double rollerAmps = 0.0;
        public double rollerTempC = 0.0;
        public boolean isDown = false;
        public boolean isStowed = false;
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

        // The intake starts stowed, so that's zero.
        dropdownEncoder.setPosition(STOW_POSITION);
        dropdownPid.setTolerance(POSITION_TOLERANCE);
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
        lastState = currentState;
    }

    private void updateInputs() {
        inputs.dropdownPosition = dropdownEncoder.getPosition();
        inputs.dropdownVelocityRPM = dropdownEncoder.getVelocity();
        inputs.dropdownVolts = dropdownMotor.getAppliedOutput() * dropdownMotor.getBusVoltage();
        inputs.dropdownAmps = dropdownMotor.getOutputCurrent();
        inputs.dropdownTempC = dropdownMotor.getMotorTemperature();
        inputs.rollerVelocityRPM = intakeMotor.getEncoder().getVelocity();
        inputs.rollerVolts = intakeMotor.getAppliedOutput() * intakeMotor.getBusVoltage();
        inputs.rollerAmps = intakeMotor.getOutputCurrent();
        inputs.rollerTempC = intakeMotor.getMotorTemperature();
        inputs.isDown = Math.abs(inputs.dropdownPosition - DOWN_POSITION) <= POSITION_TOLERANCE;
        inputs.isStowed = Math.abs(inputs.dropdownPosition - STOW_POSITION) <= POSITION_TOLERANCE;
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
                // Swing down with the PID. Once it's down, switch to holding it down.
                if (inputs.isDown || currentState == CurrentState.INTAKE_HOLD_DOWN) {
                    currentState = CurrentState.INTAKE_HOLD_DOWN;
                } else {
                    currentState = CurrentState.INTAKE;
                }
                break;
            case INTAKE_HOLD_DOWN:
                currentState = CurrentState.INTAKE_HOLD_DOWN;
                break;
            case REVERSE:
                currentState = CurrentState.REVERSE;
                break;
        }
        if (currentState != lastState) {
            dropdownPid.reset();
        }
    }

    private void applyStates() {
        switch (currentState) {
            case IDLE:
                dropdownMotor.setVoltage(0);
                intakeMotor.setVoltage(0);
                break;
            case STOW:
                moveDropdownTo(STOW_POSITION);
                intakeMotor.setVoltage(0);
                break;
            case INTAKE:
                moveDropdownTo(DOWN_POSITION);
                intakeMotor.setVoltage(ROLLER_VOLTS);
                break;
            case INTAKE_HOLD_DOWN:
                holdDropdownDown();
                intakeMotor.setVoltage(ROLLER_VOLTS);
                break;
            case REVERSE:
                holdDropdownDown();
                intakeMotor.setVoltage(-ROLLER_VOLTS);
                break;
        }
    }

    /** PID the dropdown to a position. */
    private void moveDropdownTo(double position) {
        double volts = dropdownPid.calculate(inputs.dropdownPosition, position);
        dropdownMotor.setVoltage(MathUtil.clamp(volts, -MAX_DROPDOWN_VOLTS, MAX_DROPDOWN_VOLTS));
    }

    /**
     * Keep the intake down: always push down a little, and if something knocks it up, the PID
     * pushes harder the further up it got. It only ever pushes DOWN here, never lifts the intake.
     */
    private void holdDropdownDown() {
        double correction = Math.max(0.0, dropdownPid.calculate(inputs.dropdownPosition, DOWN_POSITION));
        dropdownMotor.setVoltage(Math.min(HOLD_DOWN_VOLTS + correction, MAX_DROPDOWN_VOLTS));
    }

    public void requestIdle() {
        wantedState = WantedState.IDLE;
    }

    public void requestStow() {
        wantedState = WantedState.STOW;
    }

    public void requestIntake() {
        wantedState = WantedState.INTAKE;
    }

    public void requestIntakeHoldDown() {
        wantedState = WantedState.INTAKE_HOLD_DOWN;
    }

    public void requestReverse() {
        wantedState = WantedState.REVERSE;
    }
}
