package org.firstinspires.ftc.teamcode.Util;

import org.firstinspires.ftc.teamcode.Constants.ShooterConstants;

/**
 * Distance to the hive -> flywheel speed, from a small table of measured shots.
 * Between table points it draws a straight line; past either end it uses the end value.
 */
public final class ShotTable {
    private ShotTable() {}

    /** Flywheel target (ticks/sec) for a shot from this far away (inches). */
    public static double flywheelTps(double distanceIn) {
        return interpolate(ShooterConstants.SHOT_DISTANCES_IN, ShooterConstants.SHOT_TPS, distanceIn);
    }

    /**
     * Linear interpolation. xs must be sorted smallest to largest and the same length as ys.
     * Clamps to the first/last value outside the table.
     */
    public static double interpolate(double[] xs, double[] ys, double x) {
        if (xs.length == 0 || xs.length != ys.length) {
            throw new IllegalArgumentException("Shot table needs matching, non-empty arrays");
        }
        if (x <= xs[0]) return ys[0];
        int last = xs.length - 1;
        if (x >= xs[last]) return ys[last];

        for (int i = 1; i <= last; i++) {
            if (x <= xs[i]) {
                double t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
                return ys[i - 1] + t * (ys[i] - ys[i - 1]);
            }
        }
        return ys[last];   // not reached when xs is sorted
    }
}