package frc.robot.util;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.DriverStation;

/** Helpers for SPARK MAX motor controllers. */
public final class SparkUtil {
    private SparkUtil() {}

    /**
     * Sends the settings to a SPARK MAX. If that SPARK MAX rejects them (old or too-new firmware,
     * wrong ID, not on CAN), REVLib throws an error that would stop the WHOLE robot program, drive
     * included. This catches it, prints which motor failed in the Driver Station, and keeps going,
     * so one bad mechanism motor can't take the drive down with it.
     */
    public static void configureSafely(SparkMax motor, SparkMaxConfig config, String name) {
        try {
            motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        } catch (RuntimeException e) {
            DriverStation.reportError(
                "SPARK MAX " + motor.getDeviceId() + " (" + name + ") rejected its settings and may not work: "
                    + e.getMessage() + ". Update its firmware in REV Hardware Client.",
                false);
        }
    }
}
