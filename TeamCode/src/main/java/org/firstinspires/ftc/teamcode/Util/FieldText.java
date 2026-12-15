package org.firstinspires.ftc.teamcode.Util;

/**
 * Field directions in words, so telemetry can be checked from ANY point of view.
 *
 * Field coordinates (the same ones the auto plan uses):
 *   (0, 0) is the corner on the AUDIENCE side, next to the RED drivers' wall.
 *   +x points toward the BLUE wall. +y points away from the audience, toward the FAR wall.
 *   Headings: 0 = facing +x, 90 = facing +y, counterclockwise is positive.
 */
public final class FieldText {
    private FieldText() {}

    /** The wall a field angle (radians) points toward, rounded to the nearest of the four. */
    public static String toward(double angleRad) {
        long quarter = Math.floorMod(Math.round(angleRad / (Math.PI / 2)), 4L);
        if (quarter == 0) return "BLUE wall (+x)";
        if (quarter == 1) return "FAR wall (+y)";
        if (quarter == 2) return "RED wall (-x)";
        return "AUDIENCE (-y)";
    }
}
