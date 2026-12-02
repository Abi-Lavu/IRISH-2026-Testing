package frc.robot.util;

import frc.robot.Constants.ShotConstants;

/**
 * Distance to the hub (meters, from the Limelight) -> flywheel RPM.
 *
 * <p>MEASURE: a week before comp, shoot from several distances, write down the RPM that scores
 * at each one, and add a row for each below (smallest distance first). Between two rows it
 * blends the two RPMs. Closer than the first row or farther than the last uses that end row.
 */
public class LookUpTable {
    private static class LookUpTableEntry {
        final double distance;
        final double rpm;

        public LookUpTableEntry(double distance, double rpm) {
            this.distance = distance;
            this.rpm = rpm;
        }
    }

    private static final LookUpTableEntry[] LOOKUP_TABLE = {
        // new LookUpTableEntry(distance meters, flywheel RPM),
        // new LookUpTableEntry(2.5, 3000),
    };

    /** Flywheel RPM for this distance. Uses ShotConstants.fallbackRPM until the table has rows. */
    public static double getRPM(double distance) {
        if (LOOKUP_TABLE.length == 0) {
            return ShotConstants.fallbackRPM;
        }

        if (distance <= LOOKUP_TABLE[0].distance) {
            return LOOKUP_TABLE[0].rpm;
        }

        if (distance >= LOOKUP_TABLE[LOOKUP_TABLE.length - 1].distance) {
            return LOOKUP_TABLE[LOOKUP_TABLE.length - 1].rpm;
        }

        // Find the two rows on either side and blend between them.
        for (int i = 0; i < LOOKUP_TABLE.length - 1; i++) {
            LookUpTableEntry lower = LOOKUP_TABLE[i];
            LookUpTableEntry upper = LOOKUP_TABLE[i + 1];

            if (distance >= lower.distance && distance <= upper.distance) {
                double t = (distance - lower.distance) / (upper.distance - lower.distance);
                return lerp(lower.rpm, upper.rpm, t);
            }
        }

        // Should never get here.
        return LOOKUP_TABLE[LOOKUP_TABLE.length - 1].rpm;
    }

    /** Goes from a (t = 0) to b (t = 1). */
    private static double lerp(double a, double b, double t) {
        return a + (b - a) * t;
    }
}
