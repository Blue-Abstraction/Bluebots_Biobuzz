package org.firstinspires.ftc.teamcode.Util;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Constants.ShooterConstants;

import java.util.Arrays;

/**
 * Where the robot is -> flywheel speed, from the shots the team measured.
 *
 * The hood is fixed, so:
 *   - speed vs distance is a CURVE, not a straight line (close shots have to arc higher);
 *   - a shot from the side of a hive's opening needs a different speed than a straight-on shot.
 * So there is one ROW of measured shots per angle off straight-on (0, 30 and 60 degrees;
 * ShooterConstants.SHOTS_0_DEG_IN / _TPS and so on). Each row is any number of shots, at any
 * distances: the distance (in) and the speed (tps) that scored there.
 *
 * For each row a curve is fitted through its shots: a quadratic with 3 or more distances, a
 * straight line with 2, just the value with 1. The curve is only used between that row's
 * shortest and longest shot (a quadratic can swing wildly past its data); outside, the end
 * value is used. Then the rows are blended by angle. An EMPTY row means "not recorded yet":
 * it's skipped, and the nearest recorded row is used instead.
 */
public final class ShotTable {
    private ShotTable() {}

    /** The angle of each row, in degrees off straight-on. */
    public static final double[] ROW_ANGLES_DEG = {0, 30, 60};

    private static double[][] rowDistances() {
        return new double[][]{
                ShooterConstants.SHOTS_0_DEG_IN, ShooterConstants.SHOTS_30_DEG_IN, ShooterConstants.SHOTS_60_DEG_IN};
    }

    private static double[][] rowSpeeds() {
        return new double[][]{
                ShooterConstants.SHOTS_0_DEG_TPS, ShooterConstants.SHOTS_30_DEG_TPS, ShooterConstants.SHOTS_60_DEG_TPS};
    }

    /** Flywheel target (ticks/sec) for a shot from this robot position at this hive. */
    public static double flywheelTps(Pose robot, Pose hive) {
        return flywheelTps(AutoAim.distanceToGoal(robot, hive), AutoAim.angleOffOpeningDeg(robot, hive));
    }

    /** Flywheel target (ticks/sec) for a shot from this far away (inches) and this far off straight-on (degrees). */
    public static double flywheelTps(double distanceIn, double angleDeg) {
        return lookup(ROW_ANGLES_DEG, rowDistances(), rowSpeeds(), distanceIn, angleDeg);
    }

    /**
     * Each recorded row gives a speed for this distance (from its fitted curve), then those are
     * blended by angle. Empty rows are skipped. Throws if no row is recorded, or a row's distance
     * and speed lists differ in length (callers catch that and use a default speed, so a typo
     * can't crash an OpMode).
     */
    public static double lookup(double[] rowAngles, double[][] rowDistances, double[][] rowSpeeds,
                                double distance, double angle) {
        double[] angles = new double[rowAngles.length];
        double[] speeds = new double[rowAngles.length];
        int recorded = 0;
        for (int i = 0; i < rowAngles.length; i++) {
            double[] d = rowDistances[i], s = rowSpeeds[i];
            if (d == null || s == null || d.length != s.length) {
                throw new IllegalArgumentException("Shot table row " + rowAngles[i]
                        + " deg: distances and speeds differ in length");
            }
            if (d.length == 0) continue;   // not recorded yet
            angles[recorded] = rowAngles[i];
            speeds[recorded] = fitRow(d, s, distance);
            recorded++;
        }
        if (recorded == 0) {
            throw new IllegalArgumentException("Shot table has no recorded shots");
        }
        return interpolate(Arrays.copyOf(angles, recorded), Arrays.copyOf(speeds, recorded), angle);
    }

    /**
     * The speed for this distance from one row's shots: a least-squares quadratic with 3 or more
     * different distances, a line with 2, the average with 1. Only between the row's shortest
     * and longest shot; past either end it uses the curve's value at that end.
     */
    public static double fitRow(double[] distances, double[] speeds, double distance) {
        int n = distances.length;
        double lo = distances[0], hi = distances[0], mean = 0;
        for (double d : distances) {
            lo = Math.min(lo, d);
            hi = Math.max(hi, d);
            mean += d / n;
        }
        double u = Math.max(lo, Math.min(hi, distance)) - mean;   // centered: keeps the math accurate

        int distinct = (int) Arrays.stream(distances).distinct().count();
        if (distinct == 1) {
            return Arrays.stream(speeds).average().orElse(0);
        }

        // Sums for the least-squares fit, with x = distance - mean.
        double s1 = 0, s2 = 0, s3 = 0, s4 = 0, y0 = 0, y1 = 0, y2 = 0;
        for (int i = 0; i < n; i++) {
            double x = distances[i] - mean, x2 = x * x;
            s1 += x;
            s2 += x2;
            s3 += x2 * x;
            s4 += x2 * x2;
            y0 += speeds[i];
            y1 += speeds[i] * x;
            y2 += speeds[i] * x2;
        }

        if (distinct == 2) {
            // Line: a + b*x  (s1 is 0 because x is centered).
            return y0 / n + (y1 / s2) * u;
        }

        // Quadratic: a + b*x + c*x^2. Solve the 3x3 normal equations.
        double[] abc = solve3(new double[][]{
                {n,  s1, s2, y0},
                {s1, s2, s3, y1},
                {s2, s3, s4, y2}});
        return abc[0] + abc[1] * u + abc[2] * u * u;
    }

    /** Gaussian elimination for 3 equations; each row is {coefficients..., right-hand side}. */
    private static double[] solve3(double[][] m) {
        for (int col = 0; col < 3; col++) {
            int pivot = col;
            for (int r = col + 1; r < 3; r++) {
                if (Math.abs(m[r][col]) > Math.abs(m[pivot][col])) pivot = r;
            }
            double[] tmp = m[col];
            m[col] = m[pivot];
            m[pivot] = tmp;
            for (int r = col + 1; r < 3; r++) {
                double f = m[r][col] / m[col][col];
                for (int c = col; c < 4; c++) m[r][c] -= f * m[col][c];
            }
        }
        double[] x = new double[3];
        for (int r = 2; r >= 0; r--) {
            double sum = m[r][3];
            for (int c = r + 1; c < 3; c++) sum -= m[r][c] * x[c];
            x[r] = sum / m[r][r];
        }
        return x;
    }

    /**
     * Linear interpolation. xs must be sorted smallest to largest and the same length as ys.
     * Clamps to the first/last value outside the table. (Used to blend the rows by angle.)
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
