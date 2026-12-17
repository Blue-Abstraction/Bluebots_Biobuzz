package org.firstinspires.ftc.teamcode.Testing;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.CorrectedOTOSLocalizer;

/**
 * Plain driving with no time limit, BEFORE Pedro is fully tuned (no Foresight, no TUNED = true).
 * For measuring the OTOS, use "OTOS Calibration" instead.
 *
 * FIELD-CENTRIC (default, needs the OTOS): stick forward always drives AWAY FROM THE DRIVERS,
 * whichever way the robot faces. "Away from the drivers" = the way the robot faced at INIT,
 * or when Options was last pressed.
 *
 * gamepad1:
 *   left stick      = drive / strafe
 *   right stick     = turn
 *   options / start = reset heading: point the robot away from the drivers, then press
 *   B               = switch field-centric <-> robot-centric (to compare)
 *   Y               = zero the position (0, 0, 0); also resets "forward"
 */
@TeleOp(name = "Drive Test", group = "Testing")
public class DriveTest extends OpMode {

    private Mecanum drivetrain;   // null if the motors aren't found
    private Localizer otos;       // null if the OTOS isn't found
    private String driveError = "", otosError = "";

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
            driveError = e.getMessage();
        }
        try {
            otos = Constants.createLocalizer(hardwareMap);
        } catch (RuntimeException e) {
            otosError = e.getMessage();
        }

        telemetry.addData("Drive", drivetrain != null ? "ready" : "NOT CONNECTED: " + driveError);
        telemetry.addData("OTOS", otos != null ? "ready" : "NOT CONNECTED: " + otosError);
        if (otos != null) telemetry.addLine("Keep the robot still during INIT: the OTOS is calibrating.");
        telemetry.update();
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

        // Stick up = forward, stick right = strafe right, right stick right = turn clockwise.
        // (Pedro's DrivePowers is forward, strafe-LEFT, turn-COUNTERCLOCKWISE, hence the minus signs.)
        DrivePowers powers = new DrivePowers(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x);

        // Field-centric: turn the stick direction by however far the robot has turned from "forward".
        // The same Pedro function DriveTrain uses in the real TeleOp.
        if (useFieldCentric) {
            powers = ManualDrive.fieldCentric(powers, p.heading(), -forwardHeading);
        }
        if (drivetrain != null) drivetrain.drive(powers, true);

        telemetry.addData("Drive mode", useFieldCentric
                ? "FIELD-CENTRIC (stick forward = away from drivers)"
                : (fieldCentric ? "robot-centric (no OTOS, so no field-centric)" : "robot-centric"));
        if (p != null) {
            telemetry.addData("Robot turned from forward", "%.0f deg",
                    Math.toDegrees(Math.IEEEremainder(p.heading() - forwardHeading, 2 * Math.PI)));
            telemetry.addData("x / y (in)", "%.1f / %.1f", p.x(), p.y());
            telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(p.heading()));
        }
        if (otos instanceof CorrectedOTOSLocalizer) {
            CorrectedOTOSLocalizer c = (CorrectedOTOSLocalizer) otos;
            telemetry.addData("Heading drift", "%s, rate %.3f deg/s, removed %.1f deg",
                    c.isStill() ? "STILL (ignoring drift)" : "moving",
                    c.driftRateDegPerSec(), c.totalDriftRemovedDeg());
        }
        telemetry.addData("Drive", drivetrain != null ? "ready" : "NOT CONNECTED");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drivetrain != null) drivetrain.stop();
    }
}