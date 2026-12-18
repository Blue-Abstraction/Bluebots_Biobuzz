package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants.HardwareNames;

/**
 * Pedro Pathing setup: X-drive (configured as Mecanum: same wheel math) + SparkFun OTOS + Foresight.
 *
 * Tuning order, and when to redo each part:
 *   1. Mecanum tuner          -> drivetrainConfig     (redo if motors are rewired)
 *   2. "OTOS Calibration"     -> the OTOS_ numbers    (redo if the OTOS is moved or the robot sits lower)
 *   3. Foresight tuner        -> foresightConfig      (redo if the robot's weight changes by 5-10% or more)
 *   4. Tests (tuning page): Line, Curve, Hold, Localization
 *
 * TUNED = false makes create() return null, so DriveTrain shows NOT CONNECTED instead of
 * driving with half-finished settings.
 */
public class Constants {

    /** True once all three parts below are tuned and the Tests pass. */
    public static final boolean TUNED = true;

    // ---- 1. Mecanum tuner (works for X-drive: answer "Forward" if the wheel pushes the robot toward its front) ----
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(HardwareNames.FRONT_LEFT);
        c.frontRightName.set(HardwareNames.FRONT_RIGHT);
        c.backLeftName.set(HardwareNames.BACK_LEFT);
        c.backRightName.set(HardwareNames.BACK_RIGHT);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    /**
     * Soft start: how fast a wheel's power may GROW, per second (5 = from stopped to full power
     * in 0.2 s). 0 = OFF: Pedro's plain Mecanum, full power at once.
     * OFF since Dec 15: the robot felt too slow in auto and TeleOp, and the robot wasn't visibly
     * rocking. To bring it back, set a number above 0 (SoftStartMecanum is kept for that).
     */
    public static double DRIVE_POWER_RAMP_PER_SEC = 0;

    /** The drivetrain the autos, TeleOp and the Tests use. */
    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        if (DRIVE_POWER_RAMP_PER_SEC <= 0) {
            return new Mecanum(hardwareMap, drivetrainConfig);
        }
        return new SoftStartMecanum(hardwareMap, drivetrainConfig, DRIVE_POWER_RAMP_PER_SEC);
    }

    // ---- 2. OTOS ----
    // Our OTOS accepts its scalars but IGNORES its offset settings, so the mount angle and offset are
    // applied in our own code (pedro/CorrectedOTOSLocalizer). Measure them with the "OTOS Calibration"
    // OpMode (Testing group), in this order. It shows the number to type in after each step.
    //   1. Mount angle  (push straight forward)
    //   2. Linear scalar (push 48 in against a wall stop)
    //   3. Offset        (turn 180 degrees around the robot's center)
    //   4. Check         (spin in place: drift should stay under ~0.5 in)

    // Measured Dec 17, after the OTOS was remounted. If it's ever remounted again, redo all four steps.

    /** From five slow 70 in drives (driven, not pushed). The OTOS only accepts 0.872 to 1.127. */
    public static double OTOS_LINEAR_SCALAR = 1.017;

    /** From 10 careful full turns (Dec 13-14, before the remount). */
    public static double OTOS_ANGULAR_SCALAR = 0.990;

    /** Turns the OTOS readings so the robot's forward is +x. Step 1. Mounted at about 45; measured 46.5. */
    public static double OTOS_MOUNT_ANGLE_DEG = 46.5;

    /**
     * Where the OTOS is, measured from the robot's center, in inches. Step 3.
     *   X = forward (+) / back (-),   Y = left (+) / right (-).
     * 0, 0 = "not measured yet": positions are then off while the robot turns.
     * Average of five slow 180-degree turns.
     */
    public static double OTOS_OFFSET_X_IN = -6.77;   // 6.8 in behind the center
    public static double OTOS_OFFSET_Y_IN = 6.93;    // 6.9 in left of the center

    /** The OTOS localizer every OpMode uses (TeleOp, autos, Drive Test, Foresight tuner, Tests). */
    /**
     * Removes the OTOS gyro's heading drift (about 0.1 deg/s measured with the robot sitting still).
     * When the OTOS camera hasn't moved for 0.5 s, heading changes count as drift, and the drift
     * rate learned then is subtracted while driving. Drive Test shows it working.
     * false = off: exactly the old behaviour.
     */
    public static boolean OTOS_DRIFT_CORRECTION = true;

    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new CorrectedOTOSLocalizer(hardwareMap, OTOS_LINEAR_SCALAR, OTOS_ANGULAR_SCALAR,
                Math.toRadians(OTOS_MOUNT_ANGLE_DEG), OTOS_OFFSET_X_IN, OTOS_OFFSET_Y_IN,
                OTOS_DRIFT_CORRECTION);
    }

    // ---- 3. Foresight ----
    // Numbers changed BY HAND after the Foresight tuner (see the robot-day checklist for why).
    // Change one at a time, redeploy, and re-run the Line and Hold tests.

    /** Heading correction strength. The tuner said 2.92, but the robot twisted back and forth on Line. */
    public static double HEADING_P = 0.925;

    /** Holding (Hold test, and TeleOp with the sticks released): how hard it corrects. 1.0 = full strength, which shook. */
    public static double HOLD_HEADING_SCALING = 0.5;
    public static double HOLD_TRANSLATIONAL_SCALING = 0.45;

    /**
     * A small constant push toward the target, so small errors still move the robot past friction.
     * 0 = off. While holding, it's multiplied by the hold scaling above.
     * Too low: stops short of the target. Too high: buzzes in place.
     */
    public static double HEADING_STATIC_PUSH = 0;
    public static double TRANSLATIONAL_STATIC_PUSH = 0.05;

    /**
     * No translational push when the robot is closer to its target than this, in inches.
     * Why: holding still, the error is a few hundredths of an inch and sensor noise flips its
     * direction many times a second, so the push flipped back and forth with it: a shiver.
     * Still shivers: raise to 0.75. Stops too far from the target: lower to 0.3.
     */
    public static double STATIC_PUSH_DEADZONE_IN = 0.5;

    /** The static push, but only when the error is bigger than the dead zone. */
    private static Controller staticPushOutsideDeadzone(double push, double deadzoneIn) {
        return (target, error) -> Math.abs(error) > deadzoneIn ? push * Math.signum(error) : 0;
    }
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // ---------- from the Foresight tuner, Dec 17 (re-run it if the robot's weight changes a lot) ----------
        // Not used from the tuner's output: headingFeedback (it gave 2.786; we use HEADING_P, 0.925,
        // because the tuner's value made the robot twist back and forth on the Line test).
        // Translational correction: "primary" for errors of 2.5 in or more, "secondary" for smaller ones.
        Controller primaryTranslationalForward = Controller.proportional(0.34945416226502973);
        Controller secondaryTranslationalForward = Controller.proportional(0.12911397536973995);
        Controller primaryTranslationalLateral = Controller.proportional(0.38685378047772095);
        Controller secondaryTranslationalLateral = Controller.proportional(0.14293213496312565);

        // Small errors get the static push added, so they still overcome friction
        // (but not inside the dead zone, where it made the robot shiver while holding).
        c.forwardTranslational.set(Controller.piecewise(
                        Controller.sum(secondaryTranslationalForward,
                                staticPushOutsideDeadzone(TRANSLATIONAL_STATIC_PUSH, STATIC_PUSH_DEADZONE_IN)))
                .put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(
                        Controller.sum(secondaryTranslationalLateral,
                                staticPushOutsideDeadzone(TRANSLATIONAL_STATIC_PUSH, STATIC_PUSH_DEADZONE_IN)))
                .put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.019394664858319335));
        c.brake.set(Controller.proportionalFeedforward(0.016485465129571435));

        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.705047456974061, -0.2462209069618802));
        c.linearBrakeCoefficients.set(Matrix.diag(0.06081894184615988, 0.029018344195638212));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012758879716579326, 0.0019080122638701167));

        c.maxAchievableForwardVelocity.set(65.98662261145537);
        c.maxAchievableStrafeVelocity.set(67.63641507435815);
        c.naturalForwardDeceleration.set(65.63411031504236);
        c.naturalStrafeDeceleration.set(70.32314099574718);

        // ---------- hand-adjusted (the settings above) ----------
        c.headingFeedback.set(Controller.proportional(HEADING_P));
        c.headingStaticFF.set(Controller.staticFeedforward(HEADING_STATIC_PUSH));
        c.holdPointHeadingScaling.set(HOLD_HEADING_SCALING);
        c.holdPointTranslationalScaling.set(HOLD_TRANSLATIONAL_SCALING);
    });

    public static Follower create(HardwareMap hardwareMap) {
        if (!TUNED) return null;
        return new Follower(
                createLocalizer(hardwareMap),
                createDrivetrain(hardwareMap),
                new Foresight(foresightConfig));
    }
}