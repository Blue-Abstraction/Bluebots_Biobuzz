package org.firstinspires.ftc.teamcode.Util;

public final class AngleUtil {
    private AngleUtil() {}

    /** Wraps an angle to (-π, π] so differences always take the short way around. */
    public static double wrap(double rad) {
        while (rad > Math.PI)   rad -= 2 * Math.PI;
        while (rad <= -Math.PI) rad += 2 * Math.PI;
        return rad;
    }
}