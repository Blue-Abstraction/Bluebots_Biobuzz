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
    // Heading: 180 = the robot's FRONT faces the RED drivers' wall (-x; left, seen from the
    // audience). The robot never turns in this plan, so every heading is 180. Only the front and
    // back intakes are on the robot, so it faces the way it drives into the corner and picks up
    // front-first. The robot is square (L = W), so "L / 2 from the wall" is right on every side.
    // The turret, not the robot, points the shooter at the hive (the hood is fixed).
    //
    // THE ROUTE (Dec 18 plan; red, seen from the audience):
    //   1-2  START: in front of the near hive, against the audience wall. Shoot the preload
    //        (the hive is to the robot's right: turret about -90 deg).
    //   3-4  Forward along the audience wall into the corner, intaking. Collect the pollen there.
    //   5    UNDER THE HIVES: a curve back into line with the hives, then straight up under them.
    //   6    SHOOT_2: against the far wall, behind the far hive. Shoot (the hive is to the robot's
    //        left: turret about +90 deg).
    //   7    Curve into the park box: straight down first, away from the flower next to SHOOT_2.
    // (Pollen can't be picked up from the flowers, so there's no second collect.)

    /** The start and shooting spot #2 are lined up with the red hives. */
    private static final double HIVE_X = FieldConstants.RED_NEAR.x();   // 58.75

    /** The robot's heading for the whole auto: front toward the red wall (see above). */
    private static final double HEADING = 180;

    /** Steps 1-2: start here, in front of the near hive against the audience wall; shoot the preload. */
    public static double START_X = HIVE_X;
    public static double START_Y = L / 2;
    public static double START_HEADING_DEG = HEADING;

    /** Steps 3-4: collect the pollen in the corner. */
    public static double COLLECT_1_X = W / 2;
    public static double COLLECT_1_Y = L / 2;
    public static double COLLECT_1_HEADING_DEG = HEADING;

    /**
     * Step 5, under the hives. A curve from the corner into line with the hives, then straight up.
     * The control point pulls the curve along the audience wall first (the robot doesn't pass
     * through it). UNDER_HIVE_START_Y is where the curve ends and the straight part starts: the
     * robot is lined up there, with its front (UNDER_HIVE_START_Y + L/2 = 45) still short of the
     * hive frame (about 51), so it goes in straight.
     */
    public static double UNDER_HIVE_CONTROL_X = HIVE_X;
    public static double UNDER_HIVE_CONTROL_Y = L / 2;
    public static double UNDER_HIVE_START_Y = 36;

    /** Step 6: shooting spot #2, against the far wall behind the far hive (turret about +90 deg). */
    public static double SHOOT_2_X = HIVE_X;
    public static double SHOOT_2_Y = FIELD - L / 2;
    public static double SHOOT_2_HEADING_DEG = HEADING;

    /**
     * Step 7: park. The robot sits about 0.05 in from the flower at SHOOT_2, so it first goes
     * straight DOWN to PARK_DROP_Y (top edge 9 in below the flower, bottom edge 13 in above the
     * hive frame), then follows a curve into the park box. The control point, by the red wall at
     * that height, makes it travel left ABOVE the hive and then come down along the wall.
     */
    public static double PARK_X = W / 2;
    public static double PARK_Y = FIELD - 48 + L / 2;        // 93.5 + L/2
    public static double PARK_HEADING_DEG = HEADING;
    public static double PARK_DROP_Y = 118;
    public static double PARK_CONTROL_X = W / 2;
    public static double PARK_CONTROL_Y = PARK_DROP_Y;

    // ------------------------------------------------------------------ timings

    /**
     * Flywheel speeds, in ticks per second. Normally the auto takes the speed from the shot table
     * (ShooterConstants.SHOTS_..._DEG_IN / _TPS), like TeleOp. These fixed speeds are used only
     * when USE_SHOT_TABLE is false, or if the table is broken (a row's distance and speed lists
     * differ in length, or nothing is recorded).
     */
    public static double SHOOT_1_TPS = 1400;   // from the start spot
    public static double SHOOT_2_TPS = 1400;   // from shooting spot #2

    /**
     * Aim the turret at the hive, like TeleOp's auto-aim (start spot -> near hive, shooting spot #2
     * -> far hive, for red). While driving, the turret holds the angle for the NEXT shot instead,
     * so it doesn't whip around under the hives and is already about right on arrival.
     * Needs the turret encoder and the OTOS; without either, the turret stays off.
     */
    public static boolean AIM_TURRET = true;

    /** Fire only when the turret is within this many degrees of the hive (and the flywheel is at speed). */
    public static double AIM_READY_DEG = 2.0;

    /** How long to keep feeding once firing starts (long enough to empty the robot). */
    public static double FEED_SECONDS = 1.5;

    /** Step 4: wait at the corner with the intake running. */
    public static double COLLECT_WAIT_SECONDS = 2.0;

    /**
     * Safety limits: if a step takes longer than this, move on anyway.
     * Without these, a flywheel that never reaches speed, a turret that never settles on the
     * hive, or a path that never finishes would freeze the whole auto in one step.
     */
    public static double SPIN_UP_TIMEOUT_SECONDS = 2.0;
    public static double PATH_TIMEOUT_SECONDS = 5.0;
}
