package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.SparkUtil;
import frc.robot.Constants.IntakeConstants;

/**
 * Intake: a dropdown NEO (the arm) and a roller NEO that pulls fuel in.
 *
 * <p>2026-12-12 (mentor's plan): THE INTAKE STARTS STOWED (UP, on its top hard stop).
 * The first LT press drops it: the dropdown pushes DOWN (DROPDOWN_PUSH_VOLTS) until the motor
 * stalls on the ground (speed under STALL_RPM for STALL_SECONDS), or DROP_TIMEOUT_SECONDS passes.
 * Then the dropdown is cut to 0 V for the rest of the match; brake mode + 105:1 gearing hold it.
 * It never goes back up (until the robot code restarts). LT then only turns the rollers on and off.
 * Positive voltage = intake moves DOWN.
 */
public class Intake extends SubsystemBase {
    // ---------------------------- Tuning values ----------------------------
    /** Push DOWN while dropping. Geared 105:1, so a little is a lot. Raise if it drops too slowly. */
    private static final double DROPDOWN_PUSH_VOLTS = 1.0;
    /** Ignore the speed for this long after the drop starts (the motor is still speeding up). */
    private static final double DROP_IGNORE_SECONDS = 0.3;
    /** Motor RPM under this counts as "stopped" (it hit the ground). Free speed at 1 V is about 450 RPM. */
    private static final double STALL_RPM = 100.0;
    /** Must stay under STALL_RPM this long before cutting the motor. */
    private static final double STALL_SECONDS = 0.2;
    /** Safety: cut the dropdown after this long no matter what. */
    private static final double DROP_TIMEOUT_SECONDS = 3.0;
    /** Roller voltage when intaking. Reverse uses the negative. */
    private static final double ROLLER_VOLTS = 8.0;

    /**
     * Max amps for the dropdown NEO. 105:1 gearing means 5 A is still plenty at the arm.
     * If it can't swing the intake down, raise to 10.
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
    /** True after the first LT press. */
    private boolean dropped = false;
    /** True once the dropdown hit the ground (or timed out): motor off for the rest of the match. */
    private boolean dropDone = false;
    private double dropStartTime = 0.0;
    /** When the motor first went under STALL_RPM (NaN while it's moving). */
    private double slowSince = Double.NaN;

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
        /** Dropdown finished dropping and is cut off. */
        public boolean dropDone = false;
        public double dropdownVelocityRPM = 0.0;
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
        inputs.dropdownVelocityRPM = dropdownEncoder.getVelocity();
        inputs.dropDone = dropDone;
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
                if (!dropped) {
                    // First LT press: start the drop. It never goes back up.
                    dropped = true;
                    dropStartTime = Timer.getFPGATimestamp();
                }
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

    /**
     * 0 V until dropped. Then push down until the motor stops on the ground (or times out),
     * then 0 V for good. Never lifts.
     */
    private double dropdownVolts() {
        if (!dropped || dropDone) {
            return 0.0;
        }
        double now = Timer.getFPGATimestamp();
        double elapsed = now - dropStartTime;
        if (elapsed >= DROP_TIMEOUT_SECONDS) {
            dropDone = true;
            return 0.0;
        }
        if (elapsed >= DROP_IGNORE_SECONDS && Math.abs(inputs.dropdownVelocityRPM) < STALL_RPM) {
            if (Double.isNaN(slowSince)) {
                slowSince = now;
            } else if (now - slowSince >= STALL_SECONDS) {
                dropDone = true; // hit the ground
                return 0.0;
            }
        } else {
            slowSince = Double.NaN;
        }
        return DROPDOWN_PUSH_VOLTS;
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
