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
import edu.wpi.first.networktables.BooleanSubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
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
    // Measured 2026-12-12 (after the dropdown fix): the intake rests on the carpet at about 19.4 motor
    // rotations. Set a little above that, so it counts as "down" just before touching and the hold-down
    // then presses it in.
    private static final double DOWN_POSITION = 19.0;
    /** Dropdown position when stowed. 0 because the encoder is zeroed with the intake stowed. */
    private static final double STOW_POSITION = 0.0;
    /** Close enough to a position to count as "there", in motor rotations. */
    private static final double POSITION_TOLERANCE = 0.5;

    /** Dropdown PID (volts per motor rotation of error). P only to start; leave I and D at 0 unless it needs them. */
    private static final double DROPDOWN_P = 0.1;
    private static final double DROPDOWN_I = 0.0;
    private static final double DROPDOWN_D = 0.0;
    /** Most voltage the PID can give the dropdown, so it doesn't slam. */
    private static final double MAX_DROPDOWN_VOLTS = 8.0;
    /** Small constant push down while the intake is down, so a hit can't knock it up. */
    private static final double HOLD_DOWN_VOLTS = 2.0;

    /**
     * Once the intake has gone all the way down, it never comes back up (until the robot code restarts).
     * After that, "stow" just holds it down with the rollers off. Set to false to allow stowing again.
     */
    private static final boolean STAY_DOWN_ONCE_DOWN = true;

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

    // ---------------------------- Live tuning from the dashboard ("Intake PID" tab) ----------------------------
    // Only used while the dashboard's Tuning switch is ON. Off (or dashboard closed) = the code values above.
    // When the numbers are good, copy them into the constants above and redeploy.
    private final BooleanSubscriber tuneEnabledSub = NetworkTableInstance.getDefault().getBooleanTopic("/Dashboard/IntakeTune").subscribe(false);
    private final DoubleSubscriber tunePSub = NetworkTableInstance.getDefault().getDoubleTopic("/Dashboard/IntakeP").subscribe(DROPDOWN_P);
    private final DoubleSubscriber tuneISub = NetworkTableInstance.getDefault().getDoubleTopic("/Dashboard/IntakeI").subscribe(DROPDOWN_I);
    private final DoubleSubscriber tuneDSub = NetworkTableInstance.getDefault().getDoubleTopic("/Dashboard/IntakeD").subscribe(DROPDOWN_D);
    private final DoubleSubscriber tuneDownSub = NetworkTableInstance.getDefault().getDoubleTopic("/Dashboard/IntakeDownPosition").subscribe(DOWN_POSITION);
    private final DoubleSubscriber tuneMaxVoltsSub = NetworkTableInstance.getDefault().getDoubleTopic("/Dashboard/IntakeMaxVolts").subscribe(MAX_DROPDOWN_VOLTS);
    private final DoubleSubscriber tuneHoldVoltsSub = NetworkTableInstance.getDefault().getDoubleTopic("/Dashboard/IntakeHoldVolts").subscribe(HOLD_DOWN_VOLTS);
    /** The values in use this loop (code constants, or dashboard values while tuning). */
    private boolean tuning = false;
    private double downPosition = DOWN_POSITION;
    private double maxDropdownVolts = MAX_DROPDOWN_VOLTS;
    private double holdDownVolts = HOLD_DOWN_VOLTS;
    /** Where the dropdown is being sent right now (NaN when the PID isn't running). */
    private double dropdownSetpoint = Double.NaN;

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
        REVERSE,
        /** Was asked to stow, but it has already been down: hold it down, rollers off. */
        STAY_DOWN
    }

    public WantedState wantedState = WantedState.IDLE;
    public CurrentState currentState = CurrentState.IDLE;
    private CurrentState lastState = CurrentState.IDLE;
    /** True once the intake has reached the down position (see STAY_DOWN_ONCE_DOWN). */
    private boolean hasBeenDown = false;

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
        public boolean hasBeenDown = false;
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
        updateTuning();
        updateInputs();
        Logger.processInputs("Intake", inputs);
        handleStates();
        applyStates();
        lastState = currentState;

        Logger.recordOutput("Intake/PID/Tuning", tuning);
        Logger.recordOutput("Intake/PID/P", dropdownPid.getP());
        Logger.recordOutput("Intake/PID/I", dropdownPid.getI());
        Logger.recordOutput("Intake/PID/D", dropdownPid.getD());
        Logger.recordOutput("Intake/PID/DownPosition", downPosition);
        Logger.recordOutput("Intake/PID/MaxVolts", maxDropdownVolts);
        Logger.recordOutput("Intake/PID/HoldVolts", holdDownVolts);
        Logger.recordOutput("Intake/PID/Setpoint", dropdownSetpoint);
        Logger.recordOutput("Intake/PID/Error", Double.isNaN(dropdownSetpoint) ? 0.0 : dropdownSetpoint - inputs.dropdownPosition);
    }

    /** Pick the code values, or the dashboard's while its Tuning switch is on. Bad numbers are ignored. */
    private void updateTuning() {
        tuning = tuneEnabledSub.get();
        double p = DROPDOWN_P, i = DROPDOWN_I, d = DROPDOWN_D;
        downPosition = DOWN_POSITION;
        maxDropdownVolts = MAX_DROPDOWN_VOLTS;
        holdDownVolts = HOLD_DOWN_VOLTS;
        if (tuning) {
            p = okOr(tunePSub.get(), p, 0, 20);
            i = okOr(tuneISub.get(), i, 0, 5);
            d = okOr(tuneDSub.get(), d, 0, 5);
            downPosition = okOr(tuneDownSub.get(), downPosition, 0, 60);
            maxDropdownVolts = okOr(tuneMaxVoltsSub.get(), maxDropdownVolts, 0, 8);
            holdDownVolts = okOr(tuneHoldVoltsSub.get(), holdDownVolts, 0, 4);
        }
        if (p != dropdownPid.getP() || i != dropdownPid.getI() || d != dropdownPid.getD()) {
            dropdownPid.setPID(p, i, d);
            dropdownPid.reset();
        }
    }

    /** value if it's a real number between min and max, otherwise fallback. */
    private static double okOr(double value, double fallback, double min, double max) {
        return Double.isFinite(value) && value >= min && value <= max ? value : fallback;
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
        inputs.isDown = Math.abs(inputs.dropdownPosition - downPosition) <= POSITION_TOLERANCE;
        inputs.isStowed = Math.abs(inputs.dropdownPosition - STOW_POSITION) <= POSITION_TOLERANCE;
        if (inputs.isDown) {
            hasBeenDown = true;
        }
        inputs.hasBeenDown = hasBeenDown;
        inputs.currentState = currentState.toString();
        inputs.wantedState = wantedState.toString();
    }

    private void handleStates() {
        switch (wantedState) {
            case IDLE:
                currentState = CurrentState.IDLE;
                break;
            case STOW:
                if (STAY_DOWN_ONCE_DOWN && hasBeenDown) {
                    currentState = CurrentState.STAY_DOWN;
                } else {
                    currentState = CurrentState.STOW;
                }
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
                dropdownSetpoint = Double.NaN;
                dropdownMotor.setVoltage(0);
                intakeMotor.setVoltage(0);
                break;
            case STOW:
                moveDropdownTo(STOW_POSITION);
                intakeMotor.setVoltage(0);
                break;
            case INTAKE:
                moveDropdownTo(downPosition);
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
            case STAY_DOWN:
                holdDropdownDown();
                intakeMotor.setVoltage(0);
                break;
        }
    }

    /** PID the dropdown to a position. */
    private void moveDropdownTo(double position) {
        dropdownSetpoint = position;
        double volts = dropdownPid.calculate(inputs.dropdownPosition, position);
        dropdownMotor.setVoltage(MathUtil.clamp(volts, -maxDropdownVolts, maxDropdownVolts));
    }

    /**
     * Keep the intake down: always push down a little, and if something knocks it up, the PID
     * pushes harder the further up it got. It only ever pushes DOWN here, never lifts the intake.
     */
    private void holdDropdownDown() {
        dropdownSetpoint = downPosition;
        double correction = Math.max(0.0, dropdownPid.calculate(inputs.dropdownPosition, downPosition));
        dropdownMotor.setVoltage(Math.min(holdDownVolts + correction, maxDropdownVolts));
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
