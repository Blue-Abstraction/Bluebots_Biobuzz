package org.firstinspires.ftc.teamcode.Testing;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.OTOSLocalizer;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Constants.HardwareNames;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Plain driving for testing, with no time limit, BEFORE Pedro is fully tuned.
 *
 * Uses only the tuned motor directions (Constants.drivetrainConfig) and, if it's there,
 * the OTOS (Constants.localizerConfig). It does NOT need Foresight or TUNED = true.
 *
 * FIELD-CENTRIC (default, needs the OTOS): pushing the stick forward always drives AWAY FROM THE
 * DRIVERS, whichever way the robot is facing. Only the OTOS heading is used, which is accurate
 * even while the OTOS's distances are not (heading comes from its gyro).
 * "Away from the drivers" = the way the robot faced at INIT, or when Options was last pressed.
 *
 * gamepad1:
 *   left stick      = drive / strafe
 *   right stick     = turn
 *   options / start = reset heading: point the robot away from the drivers, then press
 *   B               = switch field-centric <-> robot-centric (to compare)
 *   Y               = reset the OTOS position to (0, 0, 0) (for measuring; also resets forward)
 *
 * MEASURING THE LINEAR SCALAR: press Y, push the robot exactly TEST_DISTANCE_IN straight forward
 * (along a tile seam), stop, and read "Linear scalar to use".
 *
 * Until the OTOS tuner's block is pasted in, the position will be off by some amount; that's expected.
 *
 * OTOS CHECK: at INIT it asks the sensor for its version number over I2C. Being in the configuration
 * isn't enough: a sensor that's configured but unplugged (or on the wrong I2C port) reads "v0.0".
 * Final proof: push the robot and watch x / y / heading change.
 */
@TeleOp(name = "Drive Test", group = "Testing")
public class DriveTest extends OpMode {

    /** For measuring the linear scalar: how far you'll push the robot (inches) after pressing Y. */
    public static double TEST_DISTANCE_IN = 48;

    /** The OTOS only accepts scalars in this range. Outside it means the sensor is mounted wrong (usually height). */
    private static final double MIN_SCALAR = 0.872, MAX_SCALAR = 1.127;

    private Mecanum drivetrain;      // null if the motors aren't found
    private OTOSLocalizer otos;      // null if the OTOS isn't found
    private SparkFunOTOS sensor;     // the chip itself, to read back what it's really using
    private String driveError = "";
    private String otosStatus = "";
    private String chipLinearLine = "", chipAngularLine = "", chipMountLine = "";

    private boolean fieldCentric = true;
    /** The heading (radians) that counts as "away from the drivers". */
    private double forwardHeading = 0;
    private boolean lastResetButton = false;

    @Override
    public void init() {
        // Each part is optional: a missing OTOS shouldn't stop you from driving, and vice versa.
        try {
            drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        } catch (RuntimeException e) {
            drivetrain = null;
            driveError = e.getMessage();
        }
        // Only set up the OTOS if it actually answers.
        if (otosResponds()) {
            try {
                otos = new OTOSLocalizer(hardwareMap, Constants.localizerConfig);
                otos.setPose(new Pose(0, 0, 0));
                readChipSettings();
            } catch (RuntimeException e) {
                otos = null;
                otosStatus = "ERROR: " + e.getMessage();
            }
        }

        telemetry.addData("Drive", drivetrain != null ? "ready" : "NOT CONNECTED: " + driveError);
        telemetry.addData("OTOS", otosStatus);
        if (otos != null) telemetry.addLine("Keep the robot still during INIT: the OTOS is calibrating.");
        telemetry.update();
    }

    /**
     * Asks the OTOS for its hardware/firmware version. Only a sensor that's really plugged in
     * and talking can answer; one that isn't reads back as version 0.0.
     */
    private boolean otosResponds() {
        sensor = hardwareMap.tryGet(SparkFunOTOS.class, HardwareNames.OTOS);
        if (sensor == null) {
            otosStatus = "NOT IN CONFIG: add a SparkFun OTOS named \"" + HardwareNames.OTOS + "\"";
            return false;
        }

        SparkFunOTOS.Version hardware = new SparkFunOTOS.Version();
        SparkFunOTOS.Version firmware = new SparkFunOTOS.Version();
        try {
            sensor.getVersionInfo(hardware, firmware);
        } catch (RuntimeException e) {
            otosStatus = "IN CONFIG BUT NOT RESPONDING (" + e.getMessage() + ")";
            return false;
        }

        if (hardware.major == 0 && hardware.minor == 0) {
            otosStatus = "IN CONFIG BUT NOT RESPONDING: check the cable, and that the I2C port matches the config";
            return false;
        }

        otosStatus = String.format("CONNECTED (hardware v%d.%d, firmware v%d.%d)",
                hardware.major, hardware.minor, firmware.major, firmware.minor);
        return true;
    }

    @Override
    public void loop() {
        // Read the OTOS first, so driving uses this loop's heading.
        Pose p = null;
        if (otos != null) {
            if (gamepad1.yWasPressed()) {
                otos.setPose(new Pose(0, 0, 0));
                forwardHeading = 0;
            }
            otos.update();
            p = otos.pose();

            // Options/Start: "the way the robot faces now is away from the drivers".
            boolean resetButton = gamepad1.options || gamepad1.start;
            if (resetButton && !lastResetButton) {
                forwardHeading = p.heading();
                gamepad1.rumble(200);
            }
            lastResetButton = resetButton;
        }
        if (gamepad1.bWasPressed()) fieldCentric = !fieldCentric;
        boolean useFieldCentric = fieldCentric && p != null;

        // Same signs as Pedro's own Tests: stick up = forward, stick right = strafe right,
        // right stick right = turn clockwise. (Pedro's DrivePowers is forward, strafe-LEFT, turn-CCW.)
        DrivePowers powers = new DrivePowers(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x);

        // Field-centric: turn the stick direction by however far the robot has turned from "forward".
        // The same Pedro function DriveTrain uses in the real TeleOp.
        if (useFieldCentric) {
            powers = ManualDrive.fieldCentric(powers, p.heading(), -forwardHeading);
        }

        if (drivetrain != null) {
            drivetrain.drive(powers, true);
        }

        // ---------------------------------------------------------------- telemetry
        telemetry.addData("Drive mode", useFieldCentric
                ? "FIELD-CENTRIC (stick forward = away from drivers)"
                : (fieldCentric ? "robot-centric (no OTOS, so no field-centric)" : "robot-centric"));

        if (p != null) {
            telemetry.addData("Robot turned from forward", "%.0f deg",
                    Math.toDegrees(Math.IEEEremainder(p.heading() - forwardHeading, 2 * Math.PI)));
            telemetry.addData("OTOS", otosStatus);
            telemetry.addData("x / y (in)", "%.1f / %.1f", p.x(), p.y());
            telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(p.heading()));
            telemetry.addData("Chip linear scalar", chipLinearLine);
            telemetry.addData("Chip angular scalar", chipAngularLine);
            telemetry.addData("Chip mount angle", chipMountLine);

            // Since the last Y press: how far, and in which direction (0 = straight forward, 90 = left).
            double moved = Math.hypot(p.x(), p.y());
            telemetry.addData("Moved since Y", "%.1f in, direction %.0f deg", moved,
                    moved > 0.5 ? Math.toDegrees(Math.atan2(p.y(), p.x())) : 0.0);
            if (moved > 6) {
                // Uses the scalar the CHIP is using (not the config): the chip ignores values it rejects.
                double scalar = TEST_DISTANCE_IN / moved * chipLinear;
                boolean ok = scalar >= MIN_SCALAR && scalar <= MAX_SCALAR;
                telemetry.addData("Linear scalar to use", "%.4f  %s  (if you pushed %.0f in)", scalar,
                        ok ? "" : "OUT OF RANGE: check OTOS height (10 mm)", TEST_DISTANCE_IN);
            }
        } else {
            telemetry.addData("OTOS", otosStatus);
            telemetry.addLine("Driving only (no position)");
        }

        telemetry.addData("Drive", drivetrain != null ? "ready" : "NOT CONNECTED");
        telemetry.update();
    }

    /**
     * What the OTOS chip is ACTUALLY using, read back from it, next to what pedro/Constants asked for.
     * If they differ, the chip refused the setting (scalars must be 0.872 to 1.127), or the new
     * value never reached it (old code deployed, or the number was only changed live in Panels).
     */
    private double chipLinear = 1.0;

    /** Read once at INIT (the settings don't change while running, and I2C reads slow the loop). */
    private void readChipSettings() {
        double configLinear = Constants.localizerConfig.linearScalar.get();
        chipLinear = sensor.getLinearScalar();
        boolean linearOk = Math.abs(chipLinear - configLinear) < 0.002;
        chipLinearLine = String.format("%.3f (config %.3f) %s", chipLinear, configLinear,
                linearOk ? "OK" : "<- CHIP REJECTED IT: must be 0.872 to 1.127");
        chipAngularLine = String.format("%.3f (config %.3f)",
                sensor.getAngularScalar(), Constants.localizerConfig.angularScalar.get());

        // Pedro adds 90 degrees to the mount angle before sending it to the chip, so take it back off.
        SparkFunOTOS.Pose2D off = sensor.getOffset();
        double chipMountDeg = Math.toDegrees(Math.IEEEremainder(off.h - Math.PI / 2, 2 * Math.PI));
        chipMountLine = String.format("%.0f deg (config %.0f deg), offset x %.2f y %.2f in",
                chipMountDeg,
                Math.toDegrees(Math.IEEEremainder(Constants.localizerConfig.offset.get().heading(), 2 * Math.PI)),
                off.x, off.y);
    }

    @Override
    public void stop() {
        if (drivetrain != null) drivetrain.stop();
    }
}