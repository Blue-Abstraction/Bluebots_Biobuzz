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
    // Heading: the robot never turns in an auto, so one heading per auto (see MAIN_AUTO_HEADING_DEG
    // and PARK_AUTOS_HEADING_DEG below). The robot is square (L = W), so the spots are the same
    // whichever way it faces. The turret, not the robot, points the shooter at the hive.
    //   MAIN (long) auto: 270 = FRONT faces the AUDIENCE wall. Into the corner its RIGHT intake leads.
    //   Park autos:        90 = front faces the far wall.
    // (History: 90, then 180 while only the front/back intakes were on, then 270 for the main auto, Dec 19.)
    //
    // THE ROUTE (Dec 18 plan; red, seen from the audience):
    //   1-2  START: in front of the near hive, front against the audience wall. Shoot the preload
    //        (the hive is behind the robot: turret about 180 deg).
    //   3-4  Sideways along the audience wall into the corner, right intake first. Collect there.
    //   5    UNDER THE HIVES: a curve back into line with the hives, then straight up under them.
    //   6    SHOOT_2: back against the far wall, behind the far hive. Shoot with the turret
    //        forward (about 0 deg).
    //   7    Curve into the park box: straight down first, away from the flower next to SHOOT_2.
    // (Pollen can't be picked up from the flowers, so there's no second collect.)

    /** The start and shooting spot #2 are lined up with the red hives. */
    private static final double HIVE_X = FieldConstants.RED_NEAR.x();   // 58.75

    /** Main (long) auto and Drive Only auto: 270 = front faces the audience wall, right intake leads into the corner. */
    public static double MAIN_AUTO_HEADING_DEG = 270;

    /** The two park autos (Park From Audience Side / Far Side): 90 = front faces the far wall. */
    public static double PARK_AUTOS_HEADING_DEG = 90;

    /** Steps 1-2: start here, in front of the near hive against the audience wall; shoot the preload. */
    public static double START_X = HIVE_X;
    public static double START_Y = L / 2;

    /** Steps 3-4: collect the pollen in the corner. */
    public static double COLLECT_1_X = W / 2;
    public static double COLLECT_1_Y = L / 2;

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

    /** Step 6: shooting spot #2, against the far wall behind the far hive. */
    public static double SHOOT_2_X = HIVE_X;
    public static double SHOOT_2_Y = FIELD - L / 2;

    /**
     * Step 7: park. The robot sits about 0.05 in from the flower at SHOOT_2, so it first goes
     * straight DOWN to PARK_DROP_Y (top edge 9 in below the flower, bottom edge 13 in above the
     * hive frame), then follows a curve into the park box. The control point, by the red wall at
     * that height, makes it travel left ABOVE the hive and then come down along the wall.
     */
    public static double PARK_X = W / 2;
    public static double PARK_Y = FIELD - 48 + L / 2;        // 93.5 + L/2
    public static double PARK_DROP_Y = 118;
    public static double PARK_CONTROL_X = W / 2;
    public static double PARK_CONTROL_Y = PARK_DROP_Y;

    /**
     * AUDIENCE-SIDE PARK auto (Red / Blue Park From Audience Side): PARKS ONLY, no shooting. Same
     * START as the main auto, then ONE curve (two control points) into the park box, NOT under the hives:
     * left along the audience wall, up through the gap between the red-wall flower and the near
     * hive's frame, then into the box along the red wall. The first control point (the corner)
     * pulls it along the audience wall before it turns up; the second keeps it right of the
     * flower and left of the hive's frame corner. Simulator: about 10 in of room from each.
     */
    public static double AUDIENCE_PARK_CONTROL_1_X = W / 2;
    public static double AUDIENCE_PARK_CONTROL_1_Y = L / 2;
    public static double AUDIENCE_PARK_CONTROL_2_X = 36;
    public static double AUDIENCE_PARK_CONTROL_2_Y = 90;

    // FAR-SIDE PARK auto (Red / Blue Park From Far Side), the short one: PARKS ONLY, no shooting.
    // Starts IN THE CORNER of the far wall and the red wall (blue: the mirrored corner), front
    // against the far wall, then drives straight down along the red wall into the same park box
    // as the other autos (PARK_X / PARK_Y).

    /** Far-side park auto: start in the far / red-wall corner. */
    public static double FAR_PARK_START_X = W / 2;
    public static double FAR_PARK_START_Y = FIELD - L / 2;

    // ------------------------------------------------------------------ timings

    /**
     * Flywheel speeds for the two auto shots, in ticks per second (used while
     * ShooterConstants.USE_SHOT_TABLE is false, or if the table is broken).
     * Both shots are straight on from 45 in (the start spot and shooting spot #2 are the same
     * distance from their hives), so they should be the same number: put the robot on the start
     * spot in TeleOp, find the speed that scores with gamepad1 dpad up/down, and use it for both.
     * 1450 scored straight on from 42 in.
     */
    public static double SHOOT_1_TPS = 1450;   // from the start spot
    public static double SHOOT_2_TPS = 1450;   // from shooting spot #2

    /**
     * Aim the turret at the hive, like TeleOp's auto-aim (start spot -> near hive, shooting spot #2
     * -> far hive, for red). While driving, the turret holds the angle for the NEXT shot instead,
     * so it doesn't whip around under the hives and is already about right on arrival.
     * Needs the turret encoder and the OTOS; without either, the turret stays off.
     */
    public static boolean AIM_TURRET = true;

    /** Fire only when the turret is within this many degrees of the hive (and the flywheel is at speed). */
    public static double AIM_READY_DEG = 2.0;

    // ------------------------------------------------------------------ feeding, with pauses
    // "At speed" = within ShooterConstants.AT_SPEED_TOLERANCE_TPS of the target (the same READY
    // as TeleOp's telemetry).
    //
    // 1. Before the first ball, the flywheel must stay at speed for SPIN_UP_SETTLE_SECONDS in a
    //    row (not just pass through the target once while still speeding up), and the turret
    //    must be on the hive.
    // 2. Then the dye rotor turns forward until a ball hits the flywheel (the flywheel slows).
    //    It stops right away, PAUSES for at least FEED_PAUSE_SECONDS and until the flywheel is
    //    back at speed, then turns again for the next ball. So there's a pause before every ball,
    //    and no ball is pushed in while the flywheel is slow.
    // 3. The shot is done after BALLS_PER_SHOT balls, or when the dye rotor has turned
    //    FEED_EMPTY_SECONDS without a ball coming out (the robot is empty).
    //
    // Still not at speed when a ball goes in? Longer FEED_PAUSE_SECONDS, or lower
    // AT_SPEED_TOLERANCE_TPS for a stricter READY. The "Feeding" telemetry line counts the balls.
    // (Dec 19: replaced the short fixed pulses, which mostly went into getting the rotor moving
    // and turned it too little.)

    /** The flywheel must stay at speed this long, in a row, before the first ball goes in. */
    public static double SPIN_UP_SETTLE_SECONDS = 0.5;

    /** Dye rotor OFF time after each ball (at least; it also waits for the flywheel to be at speed). */
    public static double FEED_PAUSE_SECONDS = 0.5;

    /** Balls the robot holds: the shot is done after this many. */
    public static int BALLS_PER_SHOT = 3;

    /**
     * Turning forward this long with no ball coming out = empty, the shot is done (for when the
     * robot has fewer balls, or a ball didn't slow the flywheel enough to be counted).
     */
    public static double FEED_EMPTY_SECONDS = 1.5;

    // ------------------------------------------------------------------ dye rotor stuck on a ball (auto only)
    // Needs the encoder plugged into the dye rotor motor's encoder port. While turning forward,
    // the auto checks every DYE_STUCK_WINDOW_SECONDS how far the dye rotor actually turned. Less
    // than DYE_STUCK_TICKS = stuck: it turns BACKWARD for DYE_UNSTICK_SECONDS, then forward again.
    // DYE_STUCK_TICKS is small on purpose: it means "it barely moved at all", so a slow dye rotor
    // still counts as turning. If the encoder never counts (unplugged), the check stays off.
    //
    // Check it: run the auto and read "turned N ticks in the last check" on the Feeding line.
    // Normal turning should be well above DYE_STUCK_TICKS.

    /** true = check for a stuck dye rotor. */
    public static boolean DYE_STUCK_CHECK = true;

    /** How much forward turning (seconds) each check looks at. */
    public static double DYE_STUCK_WINDOW_SECONDS = 0.5;

    /** Turned fewer ticks than this in one check = stuck. */
    public static double DYE_STUCK_TICKS = 10;

    /** How long to turn backward to free the ball. */
    public static double DYE_UNSTICK_SECONDS = 0.2;

    /** Most tries per shot; after that it stops checking for that shot and just feeds. */
    public static int DYE_MAX_UNSTICKS_PER_SHOT = 4;

    /**
     * true = the intake runs (all of its motors) for the WHOLE auto, from START to the end, so it
     * picks up anything it passes. false = only on the way into the corner and during the wait there.
     */
    public static boolean INTAKE_WHOLE_AUTO = true;

    /** Step 4: wait at the corner with the intake running. */
    public static double COLLECT_WAIT_SECONDS = 2.0;

    /**
     * Safety limits: if a step takes longer than this, move on anyway.
     * Without these, a flywheel that never reaches speed, a turret that never settles on the
     * hive, or a path that never finishes would freeze the whole auto in one step.
     */
    public static double SPIN_UP_TIMEOUT_SECONDS = 4.0;      // start feeding even if not at speed
    public static double FEED_RECOVER_TIMEOUT_SECONDS = 2.0; // next pulse even if not back at speed
    public static double FEED_TIMEOUT_SECONDS = 7.0;         // most one shot's feeding may take
    public static double PATH_TIMEOUT_SECONDS = 5.0;
}
