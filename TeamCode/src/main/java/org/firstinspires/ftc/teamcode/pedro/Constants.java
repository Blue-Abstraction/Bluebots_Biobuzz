package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants.HardwareNames;

/**
 * Pedro Pathing setup: X-drive (configured as Mecanum — same wheel math) + SparkFun OTOS + Foresight.
 *
 * TUNING DAY, in order:
 *   1. Mecanum tuner   -> drivetrainConfig (done)
 *   2. OTOS            -> the OTOS_ numbers below, measured with the "OTOS Calibration" OpMode
 *   3. Foresight tuner -> foresightConfig   (needs 1 and 2 first)
 *   4. Run Tests (Driving, Localization, Hold, Line, Curve)
 *   5. Only then set TUNED = true.
 *
 * Until TUNED is true, create() returns null, so DriveTrain shows NOT CONNECTED instead of
 * driving with placeholder numbers.
 */
public class Constants {

    /** Flip to true only after all three blocks below are pasted in from the tuners and Tests pass. */
    public static final boolean TUNED = false;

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

    // ---- 3. Foresight tuner ----
    // Empty until tuned. Pedro only complains about missing values when it actually uses them,
    // and nothing uses this before TUNED = true (except the Tests procedure, which you run after pasting).
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        // paste the Foresight tuner's block here
    });

    public static Follower create(HardwareMap hardwareMap) {
        if (!TUNED) return null;
        return new Follower(
                createLocalizer(hardwareMap),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig));
    }
}