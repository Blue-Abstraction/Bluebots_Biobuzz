package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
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
     * Soft start: how fast a wheel's power may GROW, per second. 5 = from stopped to full power
     * in 0.2 s. Stops and braking are not slowed down. 0 = off (full power at once).
     * Stops the robot rocking when it starts driving, which moves the OTOS and spoils x/y.
     * Applies to autos, TeleOp and the Tests (not Pedro's tuner). Still rocks: try 3.
     */
    public static double DRIVE_POWER_RAMP_PER_SEC = 5;

    /** The drivetrain the autos, TeleOp and the Tests use: Mecanum with the soft start. */
    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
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

    /** From 48 in wall-stop pushes. The OTOS only accepts 0.872 to 1.127. */
    public static double OTOS_LINEAR_SCALAR = 1.017;

    /** From 10 careful full turns. */
    public static double OTOS_ANGULAR_SCALAR = 0.990;

    /** Turns the OTOS readings so the robot's forward is +x. Step 1. */
    public static double OTOS_MOUNT_ANGLE_DEG = 47;

    /**
     * Where the OTOS is, measured from the robot's center, in inches. Step 3.
     *   X = forward (+) / back (-),   Y = left (+) / right (-).
     * 0, 0 = "not measured yet": positions are then off while the robot turns.
     */
    public static double OTOS_OFFSET_X_IN = -7.18;   // 7.2 in behind the center
    public static double OTOS_OFFSET_Y_IN = 7.08;    // 7.1 in left of the center

    /** The OTOS localizer every OpMode uses (TeleOp, autos, Drive Test, Foresight tuner, Tests). */
    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new CorrectedOTOSLocalizer(hardwareMap, OTOS_LINEAR_SCALAR, OTOS_ANGULAR_SCALAR,
                Math.toRadians(OTOS_MOUNT_ANGLE_DEG), OTOS_OFFSET_X_IN, OTOS_OFFSET_Y_IN);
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
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // ---------- from the Foresight tuner (re-run it if the robot's weight changes a lot) ----------
        // Translational correction: "primary" for errors of 2.5 in or more, "secondary" for smaller ones.
        Controller primaryTranslationalForward = Controller.proportional(0.4750940803867979);
        Controller secondaryTranslationalForward = Controller.proportional(0.17553456795529138);
        Controller primaryTranslationalLateral = Controller.proportional(0.48621896539122883);
        Controller secondaryTranslationalLateral = Controller.proportional(0.1796449157020265);

        // Small errors get the static push added, so they still overcome friction.
        c.forwardTranslational.set(Controller.piecewise(
                        Controller.sum(secondaryTranslationalForward,
                                Controller.staticFeedforward(TRANSLATIONAL_STATIC_PUSH)))
                .put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(
                        Controller.sum(secondaryTranslationalLateral,
                                Controller.staticFeedforward(TRANSLATIONAL_STATIC_PUSH)))
                .put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.019210638475875643));
        c.brake.set(Controller.proportionalFeedforward(0.016329042704494295));

        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.6416263311433827, -0.22305130337262596));
        c.linearBrakeCoefficients.set(Matrix.diag(0.05903822412895141, 0.04389897265259986));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0011648748583120473, 0.001538041625179323));

        c.maxAchievableForwardVelocity.set(62.111452410609715);
        c.maxAchievableStrafeVelocity.set(63.89302193700818);
        c.naturalForwardDeceleration.set(75.54937446170672);
        c.naturalStrafeDeceleration.set(77.22745185022825);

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