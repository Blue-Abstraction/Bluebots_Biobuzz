package org.firstinspires.ftc.teamcode.Constants;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Flywheel + feeder numbers. Placeholder values — tune them with
 * Testing/FlywheelTuner once the mechanism exists.
 */
@Configurable
public class ShooterConstants {
    // ---- Flywheel velocity control: power = kS*sign + kV*target + kP*error ----
    // Every DECODE top team with a flywheel used feedforward + a little P,
    // scaled by (nominal voltage / current voltage).
    /** Power needed just to overcome friction. */
    public static double kS = 0.0;
    /** Power per (encoder tick / second) of target speed. Tune this FIRST. */
    public static double kV = 0.0004;
    /** Extra power per tick/s of error. Tune after kV. */
    public static double kP = 0.0005;
    public static boolean REVERSED = false;

    /** "Close enough" window, in ticks per second, before we allow a shot. */
    public static double AT_SPEED_TOLERANCE_TPS = 40;

    /** Preset speeds in ticks per second. Later: replace with a distance -> speed lookup table. */
    public static double DEFAULT_TARGET_TPS = 1400;
    public static double TPS_STEP = 50;

    // Distance to hive (in) -> flywheel speed (tps). Sorted by distance, same length.
    // PLACEHOLDERS: replace with measured values.
    public static double[] SHOT_DISTANCES_IN = { 24,   40,   56,   72,   88,   100 };
    public static double[] SHOT_TPS          = { 1200, 1350, 1500, 1650, 1800, 1900 };

    public static boolean USE_SHOT_TABLE = true;   // false = always use DEFAULT_TARGET_TPS
    public static boolean TUNING_MODE = false;     // true = gamepad2 dpad sets speed by hand (for measuring)
    public static double TUNING_STEP_TPS = 25;
}
