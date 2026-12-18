package org.firstinspires.ftc.teamcode.Constants;

import com.pedropathing.math.Pose;

public final class FieldConstants {
    private FieldConstants() {}

    private static final double FIELD = RobotConstants.FIELD_WIDTH_IN;

    // Hive centers in Pedro field coords (inches), measured ±2 in.
    public static final Pose RED_NEAR  = new Pose(58.75,          54,         0);
    public static final Pose RED_FAR   = new Pose(58.75,          FIELD - 54, 0);
    public static final Pose BLUE_NEAR = new Pose(FIELD - 58.75,  54,         0);
    public static final Pose BLUE_FAR  = new Pose(FIELD - 58.75,  FIELD - 54, 0);

    // Which way each hive's OPENING faces, as a field angle in degrees (0 = toward the blue wall,
    // 90 = toward the far wall). Near hives open toward the audience, far hives toward the far
    // wall; the same for both alliances. The shot table uses this: a shot from the side of an
    // opening needs a different speed than a straight-on shot from the same distance.
    public static final double NEAR_HIVE_OPENING_DEG = -90;   // toward the audience
    public static final double FAR_HIVE_OPENING_DEG  = 90;    // toward the far wall

    // Heights from the official manual. Not used for turret aiming (that's flat 2D),
    // but you'll want them later for hood angle / flywheel speed vs. distance.
    public static final double HIVE_PEAK_HEIGHT_IN = 69.5;
    public static final double HIVE_TIPPED_LOW_IN  = 22.5;

    // Where the robot can actually shoot (measured). Between these, keep the last target.
    public static final double NEAR_ZONE_MAX_Y = 50;
    public static final double FAR_ZONE_MIN_Y  = FIELD - 50;   // 91.5
}