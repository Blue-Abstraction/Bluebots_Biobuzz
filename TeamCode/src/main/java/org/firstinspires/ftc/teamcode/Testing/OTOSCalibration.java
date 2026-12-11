package org.firstinspires.ftc.teamcode.Testing;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Constants.HardwareNames;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Measures the OTOS numbers in pedro/Constants, one step at a time, and shows the value to type in.
 * After changing a number: redeploy, then do the next step.
 *
 * Every step starts the same way: robot still, facing forward, press Y (zeroes x, y, heading).
 *
 *   1. MOUNT ANGLE   Y, then push (or drive) straight forward ~24 in.
 *                    Want: direction ~0. Otherwise type in the OTOS_MOUNT_ANGLE_DEG shown.
 *   2. LINEAR SCALAR Y, then push exactly 48 in forward against a wall stop. Do it 2-3 times.
 *                    Type in the OTOS_LINEAR_SCALAR shown (average them).
 *   3. OFFSET        Mark the robot's center on the floor. Y, then turn the robot 180 degrees around
 *                    that mark without sliding. Type in the OTOS_OFFSET_X_IN / _Y_IN shown.
 *   4. CHECK         Y, then spin in place a few times. "Drift" should stay under ~0.5 in.
 *
 * The suggested values are worked out from the numbers ALREADY in Constants, so each step can be
 * repeated: if it's right, the suggestion matches what's there.
 *
 * gamepad1: Y = zero.  Sticks drive robot-centric at reduced power (for step 1 if you prefer driving).
 */
@TeleOp(name = "OTOS Calibration", group = "Testing")
public class OTOSCalibration extends OpMode {

    /** Step 2: the distance you push, in inches. */
    public static double PUSH_DISTANCE_IN = 48;
    /** Stick power for driving during calibration. */
    public static double DRIVE_POWER = 0.4;

    /** The OTOS chip only accepts scalars in this range. */
    private static final double MIN_SCALAR = 0.872, MAX_SCALAR = 1.127;

    private Mecanum drivetrain;
    private Localizer otos;
    private SparkFunOTOS chip;
    private String status = "";
    private double chipLinearScalar = 1.0;
    private double maxDrift = 0;

    @Override
    public void init() {
        try {
            drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        } catch (RuntimeException e) {
            drivetrain = null;   // pushing by hand still works
        }

        if (otosAnswers()) {
            try {
                otos = Constants.createLocalizer(hardwareMap);
                chipLinearScalar = chip.getLinearScalar();
            } catch (RuntimeException e) {
                otos = null;
                status = "ERROR: " + e.getMessage();
            }
        }

        telemetry.addData("OTOS", status);
        if (otos != null) telemetry.addLine("Keep the robot still during INIT: the OTOS is calibrating.");
        telemetry.update();
    }

    /** Asks the OTOS for its version number: only a sensor that's plugged in and talking can answer. */
    private boolean otosAnswers() {
        chip = hardwareMap.tryGet(SparkFunOTOS.class, HardwareNames.OTOS);
        if (chip == null) {
            status = "NOT IN CONFIG: add a SparkFun OTOS named \"" + HardwareNames.OTOS + "\"";
            return false;
        }
        SparkFunOTOS.Version hardware = new SparkFunOTOS.Version();
        SparkFunOTOS.Version firmware = new SparkFunOTOS.Version();
        try {
            chip.getVersionInfo(hardware, firmware);
        } catch (RuntimeException e) {
            status = "IN CONFIG BUT NOT RESPONDING (" + e.getMessage() + ")";
            return false;
        }
        if (hardware.major == 0 && hardware.minor == 0) {
            status = "IN CONFIG BUT NOT RESPONDING: check the cable and that the I2C port matches the config";
            return false;
        }
        status = String.format("CONNECTED (hardware v%d.%d, firmware v%d.%d)",
                hardware.major, hardware.minor, firmware.major, firmware.minor);
        return true;
    }

    @Override
    public void loop() {
        if (drivetrain != null) {
            drivetrain.drive(new DrivePowers(
                    -gamepad1.left_stick_y * DRIVE_POWER,
                    -gamepad1.left_stick_x * DRIVE_POWER,
                    -gamepad1.right_stick_x * DRIVE_POWER), true);
        }

        if (otos == null) {
            telemetry.addData("OTOS", status);
            telemetry.update();
            return;
        }

        if (gamepad1.yWasPressed()) {
            otos.setPose(new Pose(0, 0, 0));
            maxDrift = 0;
            gamepad1.rumble(200);
        }
        otos.update();
        Pose p = otos.pose();
        double moved = Math.hypot(p.x(), p.y());
        double turnedDeg = Math.toDegrees(Math.IEEEremainder(p.heading(), 2 * Math.PI));
        maxDrift = Math.max(maxDrift, moved);

        telemetry.addData("OTOS", status);
        telemetry.addData("Now in Constants", "mount %.0f, scalar %.3f, offset X %.2f Y %.2f",
                Constants.OTOS_MOUNT_ANGLE_DEG, Constants.OTOS_LINEAR_SCALAR,
                Constants.OTOS_OFFSET_X_IN, Constants.OTOS_OFFSET_Y_IN);
        if (Math.abs(chipLinearScalar - Constants.OTOS_LINEAR_SCALAR) > 0.002) {
            telemetry.addLine("!! The chip REJECTED OTOS_LINEAR_SCALAR (must be 0.872 to 1.127): it's using "
                    + String.format("%.3f", chipLinearScalar));
        }
        telemetry.addData("Since Y", "x %.1f  y %.1f  moved %.1f in  turned %.0f deg",
                p.x(), p.y(), moved, turnedDeg);
        telemetry.addLine();

        // ---- 1. Mount angle: only meaningful after a straight push with no turning.
        boolean straightPush = moved > 6 && Math.abs(turnedDeg) < 10;
        if (straightPush) {
            double directionDeg = Math.toDegrees(Math.atan2(p.y(), p.x()));
            double suggested = Math.toDegrees(Math.IEEEremainder(
                    Math.toRadians(Constants.OTOS_MOUNT_ANGLE_DEG - directionDeg), 2 * Math.PI));
            telemetry.addData("1. Mount", "direction %.0f deg %s", directionDeg,
                    Math.abs(directionDeg) < 3 ? "-> GOOD" : String.format("-> OTOS_MOUNT_ANGLE_DEG = %.0f", suggested));
        } else {
            telemetry.addData("1. Mount", "press Y, push straight forward ~24 in");
        }

        // ---- 2. Linear scalar: after a straight push of PUSH_DISTANCE_IN.
        if (straightPush) {
            double scalar = PUSH_DISTANCE_IN / moved * chipLinearScalar;
            boolean ok = scalar >= MIN_SCALAR && scalar <= MAX_SCALAR;
            telemetry.addData("2. Scalar", "if you pushed %.0f in: OTOS_LINEAR_SCALAR = %.3f %s",
                    PUSH_DISTANCE_IN, scalar, ok ? "" : "(OUT OF RANGE: check the OTOS height, 10 mm)");
        } else {
            telemetry.addData("2. Scalar", "press Y, push %.0f in forward against a wall stop", PUSH_DISTANCE_IN);
        }

        // ---- 3. Offset: after turning around the center. Works for any big turn (best near 180).
        // While the center stays put, the reported position moves by (R(turn) - I) * (true - current offset),
        // so the error is that movement "undone".
        if (Math.abs(turnedDeg) > 150) {
            double h = p.heading();
            double c = Math.cos(h) - 1, s = Math.sin(h);
            double det = c * c + s * s;
            double errX = (c * p.x() + s * p.y()) / det;
            double errY = (-s * p.x() + c * p.y()) / det;
            telemetry.addData("3. Offset", "OTOS_OFFSET_X_IN = %.2f, OTOS_OFFSET_Y_IN = %.2f",
                    Constants.OTOS_OFFSET_X_IN + errX, Constants.OTOS_OFFSET_Y_IN + errY);
        } else {
            telemetry.addData("3. Offset", "press Y, turn 180 deg around the center (now %.0f)", turnedDeg);
        }

        // ---- 4. Check: spinning in place should barely move the reported position.
        telemetry.addData("4. Drift", "%.2f in (largest since Y) %s", maxDrift,
                maxDrift < 0.5 ? "GOOD (if you spun in place)" : "");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drivetrain != null) drivetrain.stop();
    }
}
