package org.firstinspires.ftc.teamcode.Util;

import com.pedropathing.math.Pose;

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

    /** Flat distance to the goal (inches). Useful later for hood angle and flywheel speed. */
    public static double distanceToGoal(Pose robot, Pose goal) {
        return Math.hypot(goal.x() - robot.x(), goal.y() - robot.y());
    }
}