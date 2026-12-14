package org.firstinspires.ftc.teamcode.Constants;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Drive settings once Pedro is tuned.
 *
 * GONE from the old version: motor directions and the write-cache tolerance.
 * Those now live in Pedro's MecanumConfig in pedro/Constants.java (the Mecanum tuner prints it for you).
 *
 */
@Configurable
public class DriveConstants {
    /** Stick values smaller than this are treated as zero. */
    public static double STICK_DEADBAND = 0.05;

    /**
     * Field-centric: the heading (radians, field coordinates) the robot has when it points
     * straight AWAY from your drivers. Red drivers stand at the left wall (x = 0), so away from
     * them is +x = 0 degrees; blue drivers stand at the opposite wall, so 180 degrees.
     */
    public static double BLUE_DRIVER_FORWARD_HEADING = Math.toRadians(180);
    public static double RED_DRIVER_FORWARD_HEADING  = Math.toRadians(0);

    /** Heading lock: turn power per radian of error, and damping on turn speed. Start here, tune live. */
    public static double HEADING_kP = 1.0;
    public static double HEADING_kD = 0.05;

    /** When the sticks are released and the robot stops, actively hold position (resists being pushed). */
    public static boolean HOLD_WHEN_IDLE = true;

    /** Where TeleOp assumes the robot starts if no auto ran (practice). Blue side; red is calculated (see Util/Alliance). PLACEHOLDER. */
    public static double DEFAULT_START_X = RobotConstants.FIELD_WIDTH_IN / 2;   // field center
    public static double DEFAULT_START_Y = RobotConstants.FIELD_WIDTH_IN / 2;
    public static double DEFAULT_START_HEADING = Math.toRadians(180);

    public static double RELOCALIZE_X = RobotConstants.ROBOT_WIDTH_IN / 2;
    public static double RELOCALIZE_Y = RobotConstants.ROBOT_LENGTH_IN / 2;
    public static double RELOCALIZE_HEADING_DEG = 90;
    public static double RELOCALIZE_HOLD_SECONDS = 0.5;
}
