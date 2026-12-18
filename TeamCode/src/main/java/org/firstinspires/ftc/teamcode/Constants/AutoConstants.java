package org.firstinspires.ftc.teamcode.Constants;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.Util.Alliance;

/**
 * The autonomous plan: positions and timings.
 *
 * All positions are written for PLAN_ALLIANCE, exactly as planned on paper.
 * The other alliance's positions are calculated (see Util/Alliance and RobotConstants.FIELD_SYMMETRY).
 *
 * Units: inches on the 141.5 x 141.5 field (RobotConstants.FIELD_WIDTH_IN); headings in DEGREES (converted in code).
 * L and W are the robot's length and width (RobotConstants), so "L / 2" means
 * "the robot's center when its back (or front) touches the wall".
 */
@Configurable
public class AutoConstants {

    /** Which alliance the paper plan was drawn for. The park spot is in the red box, so: RED. */
    public static Alliance PLAN_ALLIANCE = Alliance.RED;

    private static final double L = RobotConstants.ROBOT_LENGTH_IN;
    private static final double W = RobotConstants.ROBOT_WIDTH_IN;
    private static final double FIELD = RobotConstants.FIELD_WIDTH_IN;

    // ---------------------------------------------------------------- positions
    // Headings: 90 = the robot's front faces the FAR wall (+y). The robot never turns in this plan,
    // so every heading is 90. The robot's front is a FLAT side (the way it drives with the stick
    // pushed forward), so at 90 a flat side touches each wall and "L / 2 from the wall" is right.
    // The turret, not the robot, points the shooter at the hive.

    /** Steps 1-2: start here, and shoot from here. */
    public static double START_X = 60;
    public static double START_Y = L / 2;
    public static double START_HEADING_DEG = 90;

    /** Step 3: first collect spot (corner). */
    public static double COLLECT_1_X = W / 2;
    public static double COLLECT_1_Y = L / 2;
    public static double COLLECT_1_HEADING_DEG = 90;

    /** Steps 5, 9: shooting spot #2 (used twice). */
    public static double SHOOT_2_X = 24 + W / 2;
    public static double SHOOT_2_Y = FIELD - L / 2;
    public static double SHOOT_2_HEADING_DEG = 90;

    /** Step 7: second collect spot, reached along a curve. */
    public static double COLLECT_2_X = 48;
    public static double COLLECT_2_Y = FIELD - L / 2;
    public static double COLLECT_2_HEADING_DEG = 90;
    /** The curve's reference (control) point: it pulls the curve toward it, but the robot doesn't pass through it. */
    public static double COLLECT_2_CONTROL_X = 36;
    public static double COLLECT_2_CONTROL_Y = FIELD - 24;   // 117.5

    /** Step 11: park. */
    public static double PARK_X = W / 2;
    public static double PARK_Y = FIELD - 48 + L / 2;        // 93.5 + L/2
    public static double PARK_HEADING_DEG = 90;

    // ------------------------------------------------------------------ timings

    /**
     * Flywheel speeds, in ticks per second. Normally the auto takes the speed from the shot table
     * (ShooterConstants.SHOTS_..._DEG_IN / _TPS), like TeleOp. These fixed speeds are used only
     * when USE_SHOT_TABLE is false, or if the table is broken (a row's distance and speed lists
     * differ in length, or nothing is recorded).
     */
    public static double SHOOT_1_TPS = 1450;   // from the start spot
    public static double SHOOT_2_TPS = 1450;   // from shooting spot #2

    /**
     * Aim the turret at the hive for the whole auto, like TeleOp's auto-aim: the hive on the
     * robot's half of the field (start spot -> near hive, shooting spot #2 -> far hive, for red).
     * Needs the turret encoder and the OTOS; without either, the turret stays off.
     */
    public static boolean AIM_TURRET = true;

    /** Fire only when the turret is within this many degrees of the hive (and the flywheel is at speed). */
    public static double AIM_READY_DEG = 2.0;

    /** How long to keep feeding once firing starts (long enough to empty the robot). */
    public static double FEED_SECONDS = 1.5;

    /** Steps 4 and 8: wait at each collect spot with the intake running. */
    public static double COLLECT_WAIT_SECONDS = 2.0;

    /**
     * Safety limits: if a step takes longer than this, move on anyway.
     * Without these, a flywheel that never reaches speed, a turret that never settles on the
     * hive, or a path that never finishes would freeze the whole auto in one step.
     */
    public static double SPIN_UP_TIMEOUT_SECONDS = 2.0;
    public static double PATH_TIMEOUT_SECONDS = 5.0;
}
