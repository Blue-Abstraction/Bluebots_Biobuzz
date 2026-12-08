package org.firstinspires.ftc.teamcode.Util;
public final class PoseStorage {
    private PoseStorage() {}

    public static double xInches = 0;
    public static double yInches = 0;
    public static double headingRadians = 0;
    public static double turretAngleRad = 0;   // 0 = forward, + = left
    public static boolean valid = false;
    public static Alliance alliance = Alliance.BLUE;

    public static void save(double x, double y, double heading, double turretAngle, Alliance a) {
        xInches = x;
        yInches = y;
        headingRadians = heading;
        turretAngleRad = turretAngle;
        alliance = a;
        valid = true;
    }

    /** Call after TeleOp has used it, so a stale pose isn't reused next match. */
    public static void clear() {
        valid = false;
        turretAngleRad = 0;
    }
}