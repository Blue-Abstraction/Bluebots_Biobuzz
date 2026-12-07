package org.firstinspires.ftc.teamcode.Constants;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConstants {
    private TurretConstants() {}

    public static double SPIN_POWER = .3;
    public static boolean REVERSED = false;

    // Encoder (fill in once the hardware is decided)
    public static double ENCODER_TICKS_PER_REV = 8192;        // REV Through Bore
    public static double ENCODER_REVS_PER_TURRET_REV = 1.0;   // gear ratio
    public static boolean ENCODER_REVERSED = false;

    // Auto-aim
    public static double AIM_KP = 1.0;
    public static double AIM_KF = 0.0;
    public static double AIM_MIN_POWER = 0.05;
    public static double AIM_MAX_POWER = 0.8;
    public static double AIM_TOLERANCE_RAD = Math.toRadians(1.0);
    public static double AIM_POWER_SIGN = -1;

}
