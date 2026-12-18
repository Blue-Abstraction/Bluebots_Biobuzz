package org.firstinspires.ftc.teamcode.Util;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Constants.FieldConstants;
import org.firstinspires.ftc.teamcode.Constants.RobotConstants;

/** Pure aiming math. No hardware, so it can be checked by hand. */
public final class AutoAim {
    private AutoAim() {}

    /** Field angle from the robot to the goal (rad, CCW+, same frame as Pedro heading). */
    public static double fieldAngleToGoal(Pose robot, Pose goal) {
        return Math.atan2(goal.y() - robot.y(), goal.x() - robot.x());
    }

    /** Turret angle relative to the robot's front that points at the goal (rad, 0 = forward, + = left). */
    public static double turretTarget(Pose robot, Pose goal) {
        return AngleUtil.wrap(fieldAngleToGoal(robot, goal) - robot.heading());
    }

    /** Flat distance to the goal (inches), from the robot's center (= the turret's center). */
    public static double distanceToGoal(Pose robot, Pose goal) {
        return Math.hypot(goal.x() - robot.x(), goal.y() - robot.y());
    }

    /** Which way this hive's opening faces (field angle, rad): near hives the audience, far hives the far wall. */
    public static double openingFacing(Pose hive) {
        boolean near = hive.y() < RobotConstants.FIELD_WIDTH_IN / 2;
        return Math.toRadians(near ? FieldConstants.NEAR_HIVE_OPENING_DEG : FieldConstants.FAR_HIVE_OPENING_DEG);
    }

    /**
     * How far around from straight-on the robot is, seen from the hive, in degrees:
     * 0 = straight in front of the opening, 90 = from the side, 180 = from behind.
     * Left and right count the same.
     */
    public static double angleOffOpeningDeg(Pose robot, Pose hive) {
        double fromHive = Math.atan2(robot.y() - hive.y(), robot.x() - hive.x());
        return Math.abs(Math.toDegrees(AngleUtil.wrap(fromHive - openingFacing(hive))));
    }
}
