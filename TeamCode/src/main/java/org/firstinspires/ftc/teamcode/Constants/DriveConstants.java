package org.firstinspires.ftc.teamcode.Constants;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Driving settings for TeleOp. (Motor directions and Pedro's settings live in pedro/Constants.)
 */
@Configurable
public class DriveConstants {
    /** Stick values smaller than this are treated as zero. */
    public static double STICK_DEADBAND = 0.05;

    /**
     * Limits how fast forward/sideways power can change, in "full stick per second".
     * 0 = off (instant). 5 = full speed in 0.2 s, and stops/reversals are delayed just as much.
     * Tried 5 on Dec 15: TeleOp felt sluggish, so it's OFF. Keep it 0 unless the robot visibly rocks.
     */
    public static double STICK_RAMP_PER_SEC = 0;

    /**
     * Field-centric: the heading (radians) the robot has when it points straight AWAY from your
     * drivers. Red drivers stand at the RED wall (x = 0), so away from them is +x = 0 degrees.
     * Blue drivers stand at the BLUE wall, so 180 degrees.
     */
    public static double BLUE_DRIVER_FORWARD_HEADING = Math.toRadians(180);
    public static double RED_DRIVER_FORWARD_HEADING  = Math.toRadians(0);

    /** When the sticks are released and the robot stops, actively hold position (resists being pushed). */
    public static boolean HOLD_WHEN_IDLE = true;

    /**
     * TeleOp without an auto first (practice): where the robot is assumed to start.
     * Field center, facing AWAY FROM YOUR DRIVERS. So: set the robot down facing away from the
     * drivers before INIT. Hold Share in a corner to fix the position after that.
     */
    public static double DEFAULT_START_X = RobotConstants.FIELD_WIDTH_IN / 2;
    public static double DEFAULT_START_Y = RobotConstants.FIELD_WIDTH_IN / 2;

    /** How long Share/Back must be held to relocalize, so a bump doesn't trigger it. */
    public static double RELOCALIZE_HOLD_SECONDS = 0.5;
}
