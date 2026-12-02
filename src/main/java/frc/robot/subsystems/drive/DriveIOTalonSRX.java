package frc.robot.subsystems.drive;

import com.ctre.phoenix.ErrorCode;
import com.ctre.phoenix.motorcontrol.Faults;
import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.StickyFaults;
import com.ctre.phoenix.motorcontrol.TalonSRXControlMode;
import com.ctre.phoenix.motorcontrol.can.TalonSRX;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;

import frc.robot.Constants.DriveConstants;

/** The 4 drive CIMs on Talon SRXs (same as Irish27's DriveIOTalonSRX), plus the Pigeon 2.0 gyro. */
public class DriveIOTalonSRX implements DriveIO {
    private final TalonSRX[] motors = {
        new TalonSRX(DriveConstants.frontLeftMotorID),
        new TalonSRX(DriveConstants.frontRightMotorID),
        new TalonSRX(DriveConstants.backLeftMotorID),
        new TalonSRX(DriveConstants.backRightMotorID),
    };
    private final boolean[] inverted = {
        DriveConstants.frontLeftInverted,
        DriveConstants.frontRightInverted,
        DriveConstants.backLeftInverted,
        DriveConstants.backRightInverted,
    };
    private final Faults faults = new Faults();
    private final StickyFaults stickyFaults = new StickyFaults();

    // Pigeon 2.0 (Phoenix 6). Only used for aim assist right now, driving is still robot-centric.
    private final Pigeon2 pigeon = new Pigeon2(DriveConstants.pigeonID);
    private final StatusSignal<Angle> yaw = pigeon.getYaw();
    private final StatusSignal<AngularVelocity> yawRate = pigeon.getAngularVelocityZWorld();

    public DriveIOTalonSRX() {
        for (int i = 0; i < motors.length; i++) {
            motors[i].configFactoryDefault();
            motors[i].setNeutralMode(NeutralMode.Brake);
            motors[i].setInverted(inverted[i]);
        }

        pigeon.getConfigurator().apply(new Pigeon2Configuration());
        pigeon.setYaw(0.0);
        BaseStatusSignal.setUpdateFrequencyForAll(100, yaw, yawRate);
    }

    @Override
    public void updateInputs(DriveIOInputs inputs) {
        for (int i = 0; i < motors.length; i++) {
            TalonSRX m = motors[i];
            inputs.busVolts[i] = m.getBusVoltage();
            inputs.connected[i] = m.getLastError() == ErrorCode.OK;
            inputs.appliedPercent[i] = m.getMotorOutputPercent();
            inputs.statorAmps[i] = m.getStatorCurrent();
            inputs.supplyAmps[i] = m.getSupplyCurrent();
            inputs.tempC[i] = m.getTemperature();
            m.getFaults(faults);
            inputs.faults[i] = faults.toBitfield();
            m.getStickyFaults(stickyFaults);
            inputs.stickyFaults[i] = stickyFaults.toBitfield();
        }

        inputs.gyroConnected = BaseStatusSignal.refreshAll(yaw, yawRate).isOK();
        inputs.yawDegrees = yaw.getValueAsDouble();
        inputs.yawRateDegPerSec = yawRate.getValueAsDouble();
    }

    @Override
    public void setOutputs(double frontLeft, double frontRight, double backLeft, double backRight) {
        motors[0].set(TalonSRXControlMode.PercentOutput, frontLeft);
        motors[1].set(TalonSRXControlMode.PercentOutput, frontRight);
        motors[2].set(TalonSRXControlMode.PercentOutput, backLeft);
        motors[3].set(TalonSRXControlMode.PercentOutput, backRight);
    }
}
