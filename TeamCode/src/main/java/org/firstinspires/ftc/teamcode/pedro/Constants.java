package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OTOSConfig;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Constants.HardwareNames;

/**
 * Pedro Pathing setup: X-drive (configured as Mecanum — same wheel math) + SparkFun OTOS + Foresight.
 *
 * TUNING DAY, in order:
 *   1. Mecanum tuner   -> drivetrainConfig (done)
 *   2. OTOS            -> the OTOS_ numbers below, measured with Drive Test (done; Pedro's OTOS tuner can't, see below)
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
    // Our OTOS accepts its scalars but IGNORES its offset settings (Drive Test showed the chip's offset
    // stuck at 0). So the mount angle and offset are applied in our own code: pedro/CorrectedOTOSLocalizer.
    // Pedro's OTOS tuner relies on the chip's offset, so it can't measure these for us: use Drive Test.

    /** From Drive Test: 48 in wall-stop pushes (linear) and 10 careful turns (angular). */
    public static double OTOS_LINEAR_SCALAR = 1.088;
    public static double OTOS_ANGULAR_SCALAR = 0.9959303262121486;

    /**
     * Turns the OTOS readings so the robot's forward is +x. CHECK in Drive Test: press Y, push the
     * robot forward: x goes UP and "direction" reads about 0. If it reads about 180, use 90 instead.
     */
    public static double OTOS_MOUNT_ANGLE_DEG = -90;

    /**
     * Where the OTOS is, measured from the robot's center, in inches:
     *   X = forward (+) / back (-),   Y = left (+) / right (-).
     * From the 180 degree turn test (it read x 0.7, y 19.75 -> sensor ~10 in to one side).
     * CHECK in Drive Test: press Y, turn in place: x and y should stay within ~0.5 in of 0.
     */
    public static double OTOS_OFFSET_X_IN = 0.35;
    public static double OTOS_OFFSET_Y_IN = 9.875;

    /** The OTOS localizer every OpMode uses (Drive Test, TeleOp, autos, Foresight tuner, Tests). */
    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new CorrectedOTOSLocalizer(hardwareMap, OTOS_LINEAR_SCALAR, OTOS_ANGULAR_SCALAR,
                Math.toRadians(OTOS_MOUNT_ANGLE_DEG), OTOS_OFFSET_X_IN, OTOS_OFFSET_Y_IN);
    }

    /** Only used by Pedro's OTOS tuner, which we no longer need. Not used for driving. */
    public static OTOSConfig localizerConfig = new OTOSConfig(c -> {
        c.name.set(HardwareNames.OTOS);
        c.linearScalar.set(OTOS_LINEAR_SCALAR);
        c.angularScalar.set(OTOS_ANGULAR_SCALAR);
        c.offset.set(new Pose(0, 0));
        c.linearUnit.set(DistanceUnit.INCH);
    });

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