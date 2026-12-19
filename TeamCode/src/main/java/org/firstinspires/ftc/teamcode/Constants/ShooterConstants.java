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
    // Tuned Dec 16-17 with the Flywheel Tuner (kV measured at 1000 and 1800 tps, split into kS + kV).
    /** Power needed just to overcome friction. */
    public static double kS = 0.11;
    /** Power per (encoder tick / second) of target speed. */
    public static double kV = 0.000368;
    /** Extra power per tick/s of error. */
    public static double kP = 0.0005;
    public static boolean REVERSED = true;

    /** "Close enough" window, in ticks per second, before we allow a shot. */
    public static double AT_SPEED_TOLERANCE_TPS = 40;

    /**
     * Flywheel speed in TeleOp, in ticks per second, before any dpad adjustment. 1450 scored
     * straight on from 42 in. Drivers change it with gamepad1 dpad up/down (MANUAL_TPS_STEP a press).
     */
    public static double DEFAULT_TARGET_TPS = 1450;
    public static double MANUAL_TPS_STEP = 25;
    public static double TPS_STEP = 50;

    // ---------- Shot table: the shots that scored, one row per angle off straight-on ----------
    // For each shot, write the distance (in) and the speed (tps), at the same position in the two
    // lists. Any distances, in any order, as many as you like (more = smoother curve).
    //   Distance: flat on the floor, robot (= turret) center to the point under the hive center.
    //   Angle: 0 = straight in front of the opening, 90 = from the side; left and right are the same.
    //   Record each shot in the row nearest its angle (0, 30 or 60).
    // TUNING_MODE telemetry shows the current distance and angle, and what the table predicts there.
    // A curve is fitted through each row (quadratic with 3+ distances), and the rows are blended
    // by angle. Leave a row EMPTY { } until it's measured: the nearest recorded row is used instead.
    // Closest working shot: 34 in (24 in doesn't go in).
    public static double[] SHOTS_0_DEG_IN   = { 34,   42 };
    public static double[] SHOTS_0_DEG_TPS  = { 1525, 1450 };
    public static double[] SHOTS_30_DEG_IN  = { };
    public static double[] SHOTS_30_DEG_TPS = { };
    public static double[] SHOTS_60_DEG_IN  = { };
    public static double[] SHOTS_60_DEG_TPS = { };

    // false = no shot table: TeleOp starts at DEFAULT_TARGET_TPS and the drivers adjust it with
    //   gamepad1 dpad up/down; the autos use AutoConstants.SHOOT_1_TPS / SHOOT_2_TPS.
    // true = the table sets the speed from the robot's position; dpad up/down trims it.
    public static boolean USE_SHOT_TABLE = false;
    public static boolean TUNING_MODE = false;     // true = gamepad2 dpad sets speed by hand (for measuring)
    public static double TUNING_STEP_TPS = 25;
}
