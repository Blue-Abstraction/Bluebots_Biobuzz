package org.firstinspires.ftc.teamcode.Testing;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.OTOSLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Plain driving for testing, with no time limit, BEFORE Pedro is fully tuned.
 *
 * Uses only the tuned motor directions (Constants.drivetrainConfig) and, if it's there,
 * the OTOS (Constants.localizerConfig). It does NOT need Foresight or TUNED = true.
 * Robot-centric only: field-centric and heading lock live in DriveTrain and work after TUNED = true.
 *
 * gamepad1:
 *   left stick   = drive / strafe
 *   right stick  = turn
 *   left bumper  = hold for slow mode
 *   Y            = reset the OTOS position to (0, 0, 0)
 *
 * Until the OTOS tuner's block is pasted in, the position will be off by some amount; that's expected.
 */
@TeleOp(name = "Drive Test", group = "Testing")
public class DriveTest extends OpMode {

    /** Power multiplier while left bumper is held. */
    public static double SLOW_SCALE = 0.4;

    private Mecanum drivetrain;      // null if the motors aren't found
    private OTOSLocalizer otos;      // null if the OTOS isn't found
    private String driveError = "";

    @Override
    public void init() {
        // Each part is optional: a missing OTOS shouldn't stop you from driving, and vice versa.
        try {
            drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        } catch (RuntimeException e) {
            drivetrain = null;
            driveError = e.getMessage();
        }
        try {
            otos = new OTOSLocalizer(hardwareMap, Constants.localizerConfig);
            otos.setPose(new Pose(0, 0, 0));
        } catch (RuntimeException e) {
            otos = null;
        }

        telemetry.addData("Drive", drivetrain != null ? "ready" : "NOT CONNECTED: " + driveError);
        telemetry.addData("OTOS", otos != null ? "ready (keep the robot still during INIT)" : "NOT CONNECTED");
        telemetry.update();
    }

    @Override
    public void loop() {
        double scale = gamepad1.left_bumper ? SLOW_SCALE : 1.0;

        // Same signs as Pedro's own Tests: stick up = forward, stick right = strafe right,
        // right stick right = turn clockwise. (Pedro's DrivePowers is forward, strafe-LEFT, turn-CCW.)
        double forward = -gamepad1.left_stick_y * scale;
        double strafeLeft = -gamepad1.left_stick_x * scale;
        double turnCCW = -gamepad1.right_stick_x * scale;

        if (drivetrain != null) {
            drivetrain.drive(new DrivePowers(forward, strafeLeft, turnCCW), true);
        }

        if (otos != null) {
            if (gamepad1.yWasPressed()) otos.setPose(new Pose(0, 0, 0));
            otos.update();
            Pose p = otos.pose();
            telemetry.addData("x / y (in)", "%.1f / %.1f", p.x(), p.y());
            telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(p.heading()));
        } else {
            telemetry.addLine("OTOS not connected: driving only");
        }

        telemetry.addData("Drive", drivetrain != null ? "ready" : "NOT CONNECTED");
        telemetry.addData("Slow mode", gamepad1.left_bumper);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drivetrain != null) drivetrain.stop();
    }
}