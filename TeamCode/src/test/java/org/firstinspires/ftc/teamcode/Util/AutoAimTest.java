package org.firstinspires.ftc.teamcode.Util;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;

import org.junit.Test;

/**
 * Laptop tests for the aiming math. No robot needed.
 * Angles are checked in degrees (easier to read), to within 0.1°.
 */
public class AutoAimTest {

    private static final double TOL_DEG = 0.1;

    private static Pose robot(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }

    private static Pose goal(double x, double y) {
        return new Pose(x, y, 0);
    }

    private static void assertDeg(double expectedDeg, double actualRad) {
        assertEquals(expectedDeg, Math.toDegrees(actualRad), TOL_DEG);
    }

    // ============================================================ AngleUtil.wrap

    @Test
    public void wrap_leavesSmallAnglesAlone() {
        assertDeg(0, AngleUtil.wrap(0));
        assertDeg(90, AngleUtil.wrap(Math.toRadians(90)));
        assertDeg(-90, AngleUtil.wrap(Math.toRadians(-90)));
    }

    @Test
    public void wrap_takesTheShortWayAround() {
        assertDeg(-90, AngleUtil.wrap(Math.toRadians(270)));
        assertDeg(90, AngleUtil.wrap(Math.toRadians(-270)));
        assertDeg(10, AngleUtil.wrap(Math.toRadians(370)));
        assertDeg(-10, AngleUtil.wrap(Math.toRadians(-730)));  // two full turns the other way
    }

    @Test
    public void wrap_180IsPositive() {
        // (-180, 180]: exactly 180 stays 180, -180 becomes 180.
        assertDeg(180, AngleUtil.wrap(Math.PI));
        assertDeg(180, AngleUtil.wrap(-Math.PI));
    }

    // ============================================================ turretTarget: simple directions

    @Test
    public void goalStraightAhead_isZero() {
        // Robot faces +x, goal is further along +x.
        assertDeg(0, AutoAim.turretTarget(robot(50, 50, 0), goal(100, 50)));
    }

    @Test
    public void goalToTheLeft_isPlus90() {
        // Robot faces +x; +y is to its left.
        assertDeg(90, AutoAim.turretTarget(robot(50, 50, 0), goal(50, 100)));
    }

    @Test
    public void goalToTheRight_isMinus90() {
        assertDeg(-90, AutoAim.turretTarget(robot(50, 50, 0), goal(50, 0)));
    }

    @Test
    public void goalBehind_is180() {
        assertDeg(180, AutoAim.turretTarget(robot(50, 50, 0), goal(0, 50)));
    }

    @Test
    public void robotHeadingIsSubtracted() {
        // Same goal straight up the field (+y); robot turned to face it -> turret 0.
        assertDeg(0, AutoAim.turretTarget(robot(50, 50, 90), goal(50, 100)));
    }

    // ============================================================ turretTarget: hand-checked examples

    @Test
    public void handChecked_facingUpField() {
        // Field angle to goal = atan2(64, -60) = 133.15°. Heading 90 -> 43.15° (turn left).
        assertDeg(43.15, AutoAim.turretTarget(robot(72, 72, 90), goal(12, 136)));
    }

    @Test
    public void handChecked_facingLeft() {
        // 133.15 - 180 = -46.85° (turn right).
        assertDeg(-46.85, AutoAim.turretTarget(robot(72, 72, 180), goal(12, 136)));
    }

    @Test
    public void handChecked_facingDown_wraps() {
        // 133.15 + 90 = 223.15 -> wraps to -136.85° (short way, to the right).
        assertDeg(-136.85, AutoAim.turretTarget(robot(72, 72, -90), goal(12, 136)));
    }

    @Test
    public void headingsOneTurnApart_giveSameAnswer() {
        double a = AutoAim.turretTarget(robot(30, 40, 20), goal(80, 54));
        double b = AutoAim.turretTarget(robot(30, 40, 20 + 360), goal(80, 54));
        assertDeg(Math.toDegrees(a), b);
    }

    // ============================================================ distanceToGoal

    @Test
    public void distance_345Triangle() {
        assertEquals(50, AutoAim.distanceToGoal(robot(0, 0, 0), goal(30, 40)), 1e-9);
    }

    @Test
    public void distance_ignoresHeading() {
        double a = AutoAim.distanceToGoal(robot(10, 10, 0), goal(40, 50));
        double b = AutoAim.distanceToGoal(robot(10, 10, 123), goal(40, 50));
        assertEquals(a, b, 1e-9);
    }
}