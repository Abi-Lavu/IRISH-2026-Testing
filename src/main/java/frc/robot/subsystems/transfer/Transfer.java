package frc.robot.subsystems.transfer;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.TransferConstants;

/**
 * Transfer: the roller floor (one NEO) that moves fuel from the intake to the shooter's feeder.
 * This file only runs the motor. The Superstructure decides when.
 */
public class Transfer extends SubsystemBase {
    // ---------------------------- Tuning values (all placeholders, test on the robot) ----------------------------
    /** TUNE: transfer voltage. Reverse uses the negative. Too fast = fuel bounces, too slow = shooting is slow. */
    private static final double TRANSFER_VOLTS = 8.0;
    /** Transfer NEO is on a 40 A PDP channel. */
    private static final int TRANSFER_CURRENT_LIMIT = 40;
    // -------------------------------------------------------------------------------------------------------------

    private final SparkMax transferMotor = new SparkMax(TransferConstants.transferMotor, MotorType.kBrushless);

    public enum WantedState {
        OFF,
        FORWARD,
        REVERSE
    }

    public enum CurrentState {
        OFF,
        FORWARD,
        REVERSE
    }

    public WantedState wantedState = WantedState.OFF;
    public CurrentState currentState = CurrentState.OFF;

    @AutoLog
    public static class TransferInputs {
        public double rollerRPM = 0.0;
        public double volts = 0.0;
        public double amps = 0.0;
        public double tempC = 0.0;
        public String currentState = "OFF";
        public String wantedState = "OFF";
    }

    private final TransferInputsAutoLogged inputs = new TransferInputsAutoLogged();

    public Transfer() {
        SparkMaxConfig config = new SparkMaxConfig();
        config.idleMode(IdleMode.kBrake)
            .smartCurrentLimit(TRANSFER_CURRENT_LIMIT)
            .inverted(TransferConstants.transferInverted);
        config.encoder.velocityConversionFactor(TransferConstants.transferGearRatio);
        transferMotor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public CurrentState getTransferCurrentState() {
        return currentState;
    }

    @Override
    public void periodic() {
        updateInputs();
        Logger.processInputs("Transfer", inputs);
        handleStates();
        applyStates();
    }

    private void updateInputs() {
        inputs.rollerRPM = transferMotor.getEncoder().getVelocity();
        inputs.volts = transferMotor.getAppliedOutput() * transferMotor.getBusVoltage();
        inputs.amps = transferMotor.getOutputCurrent();
        inputs.tempC = transferMotor.getMotorTemperature();
        inputs.currentState = currentState.toString();
        inputs.wantedState = wantedState.toString();
    }

    private void handleStates() {
        switch (wantedState) {
            case OFF:
                currentState = CurrentState.OFF;
                break;
            case FORWARD:
                currentState = CurrentState.FORWARD;
                break;
            case REVERSE:
                currentState = CurrentState.REVERSE;
                break;
        }
    }

    private void applyStates() {
        switch (currentState) {
            case OFF:
                transferMotor.setVoltage(0);
                break;
            case FORWARD:
                transferMotor.setVoltage(TRANSFER_VOLTS);
                break;
            case REVERSE:
                transferMotor.setVoltage(-TRANSFER_VOLTS);
                break;
        }
    }

    public void requestOff() {
        wantedState = WantedState.OFF;
    }

    public void requestForward() {
        wantedState = WantedState.FORWARD;
    }

    public void requestReverse() {
        wantedState = WantedState.REVERSE;
    }
}
