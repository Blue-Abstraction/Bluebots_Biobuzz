package org.firstinspires.ftc.teamcode.TeleOps;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Subsystems.DyeRotor;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.PoseStorage;

/**
 * TeleOp, written once. BlueTeleOp / RedTeleOp only choose the alliance.
 *
 * gamepad1 (everything):
 *   left stick          drive & strafe (field-centric)
 *   right stick         turn
 *   right bumper        intake on / off
 *   left bumper (hold)  intake reverse
 *   A                   flywheel on / off
 *   right trigger (hold) FIRE: dye rotor feeds balls
 *   left trigger (hold) dye rotor reverse (unjam)
 *   B                   stop shooting (flywheel + dye rotor off)
 *   Y                   switch target hive (near <-> far), rumbles to confirm
 *   X                   turret auto-aim on / off   (NOT WORKING YET: needs a turret encoder)
 *   dpad left / right   turn turret by hand
 *   options / start     reset heading (the way the robot faces now = forward)
 *   share / back (hold) relocalize: robot backed into the corner
 *
 * gamepad2 (only these two):
 *   B                   intake off
 *   A                   intake reverse (stays reversed until turned off or back on)
 *
 * Every loop: buttons -> intentions (set states/targets) -> robot.update() -> telemetry.
 * The TeleOp decides WHAT the robot should do; the subsystems decide HOWz.
 */
public abstract class MainTeleOp extends OpMode {

    /**
     * Which of our two hives is up (the one you can score in). Only one is up at a time.
     * NEAR = the hive closer to the audience, FAR = the one farther away. Rename if your team calls them something else.
     * Same height, so the flywheel speed doesn't change; this only tells auto-aim where to point the turret.
     */
    private enum Hive { NEAR, FAR }

    protected Robot robot;

    // ---- What the driver has chosen (remembered between loops) ----
    private Intake.State intakeMode = Intake.State.OFF;   // set by RB, and by gamepad2 A/B
    private boolean flywheelOn = false;
    private Hive hive = Hive.NEAR;
    private boolean autoAim = false;

    // ---- For buttons that don't have xWasPressed()-style helpers on every SDK version ----
    private boolean lastRightBumper = false;
    private boolean lastResetHeadingButton = false;
    private final ElapsedTime relocalizeHold = new ElapsedTime();
    private boolean relocalizeHeld = false;
    private boolean relocalizeDone = false;

    /** Subclasses say which alliance they are. */
    protected abstract Alliance alliance();

    @Override
    public void init() {
        robot = new Robot(hardwareMap, alliance());

        // Tell Pedro where the robot is: auto's final pose if an auto just ran,
        // otherwise the default start spot (practice).
        if (PoseStorage.valid) {
            telemetry.addData("Start pose from auto", "(%.1f, %.1f, %.0f°)",
                    PoseStorage.xInches, PoseStorage.yInches, Math.toDegrees(PoseStorage.headingRadians));
            robot.driveTrain.setPose(new Pose(
                    PoseStorage.xInches, PoseStorage.yInches, PoseStorage.headingRadians));
            PoseStorage.clear(); // used once; never reuse a stale pose
        } else {
            telemetry.addLine("No pose from auto: assuming the default start spot.");
            robot.driveTrain.setPose(alliance().pose(
                    DriveConstants.DEFAULT_START_X,
                    DriveConstants.DEFAULT_START_Y,
                    DriveConstants.DEFAULT_START_HEADING));
        }

        telemetry.addLine("Initialized. Anything marked NOT CONNECTED is missing from the config.");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void loop() {
        drive();
        intake();
        shooter();
        turret();
        position();

        // One update: read sensors, run every subsystem, write hardware.
        robot.update();

        showTelemetry();
    }

    // ============================================================ controls

    private void drive() {
        robot.driveTrain.drive(
                -gamepad1.left_stick_y,   // stick UP reads negative, so flip it
                gamepad1.left_stick_x,
                gamepad1.right_stick_x);
    }

    private void intake() {
        // gamepad1 RB: toggle between IN and OFF (from reverse, it goes to IN).
        boolean rightBumper = gamepad1.right_bumper;
        if (rightBumper && !lastRightBumper) {
            intakeMode = (intakeMode == Intake.State.IN) ? Intake.State.OFF : Intake.State.IN;
        }
        lastRightBumper = rightBumper;

        // gamepad2: off and reverse only. Reverse stays on until something changes it.
        if (gamepad2.bWasPressed()) intakeMode = Intake.State.OFF;
        if (gamepad2.aWasPressed()) intakeMode = Intake.State.OUT;

        // gamepad1 LB: reverse only while held, then back to whatever was chosen.
        robot.intake.setState(gamepad1.left_bumper ? Intake.State.OUT : intakeMode);
    }

    private void shooter() {
        if (gamepad1.aWasPressed()) flywheelOn = !flywheelOn;

        if (gamepad1.yWasPressed()) {
            hive = (hive == Hive.NEAR) ? Hive.FAR : Hive.NEAR;
            // One buzz = near hive, two = far hive, so the driver knows without looking.
            if (hive == Hive.NEAR) gamepad1.rumble(200);
            else gamepad1.rumbleBlips(2);
        }

        // B wins over everything: stop shooting.
        boolean stop = gamepad1.bWasPressed();
        if (stop) flywheelOn = false;

        robot.flywheel.setTarget(flywheelOn ? ShooterConstants.DEFAULT_TARGET_TPS : 0);

        // Triggers are analog (0 to 1); past halfway counts as "held".
        if (stop) {
            robot.dyeRotor.setState(DyeRotor.State.OFF);
        } else if (gamepad1.right_trigger > 0.5) {
            robot.dyeRotor.setState(DyeRotor.State.SPIN);      // fire
        } else if (gamepad1.left_trigger > 0.5) {
            robot.dyeRotor.setState(DyeRotor.State.REVERSE);   // unjam
        } else {
            robot.dyeRotor.setState(DyeRotor.State.OFF);
        }
    }

    private void turret() {
        if (gamepad1.xWasPressed()) autoAim = !autoAim;

        // TODO (needs a turret encoder): when autoAim is on, point the turret at the selected hive.
        // Until then the dpad always works, so the driver can still aim by hand.
        if (gamepad1.dpad_right) {
            robot.turret.setState(Turret.State.SPIN_CW);
        } else if (gamepad1.dpad_left) {
            robot.turret.setState(Turret.State.SPIN_CCW);
        } else {
            robot.turret.setState(Turret.State.OFF);
        }
    }

    private void position() {
        // Options/Start: "the way I'm facing now is forward". (PS calls it Options; the SDK fills both names.)
        boolean resetHeadingButton = gamepad1.options || gamepad1.start;
        if (resetHeadingButton && !lastResetHeadingButton) {
            robot.driveTrain.resetHeading();
            gamepad1.rumble(200);
        }
        lastResetHeadingButton = resetHeadingButton;

        // Share/Back held: relocalize once, after it's been held long enough.
        boolean held = gamepad1.share || gamepad1.back;
        if (held && !relocalizeHeld) {
            relocalizeHold.reset();     // just pressed: start timing
            relocalizeDone = false;
        }
        relocalizeHeld = held;
        if (held && !relocalizeDone && relocalizeHold.seconds() >= DriveConstants.RELOCALIZE_HOLD_SECONDS) {
            robot.driveTrain.setPose(alliance().fromPlan(AutoConstants.PLAN_ALLIANCE, new Pose(
                    DriveConstants.RELOCALIZE_X,
                    DriveConstants.RELOCALIZE_Y,
                    Math.toRadians(DriveConstants.RELOCALIZE_HEADING_DEG))));
            relocalizeDone = true;      // once per hold
            gamepad1.rumble(500);
        }
    }

    // ============================================================ telemetry

    private void showTelemetry() {
        telemetry.addData("Target hive", hive);
        telemetry.addData("Flywheel", flywheelOn
                ? (robot.flywheel.atSpeed() ? "READY" : "spinning up...") + String.format(" (%.0f tps)", ShooterConstants.DEFAULT_TARGET_TPS)
                : "off");
        telemetry.addData("Intake", gamepad1.left_bumper ? "OUT (LB held)" : intakeMode.toString());
        telemetry.addData("Auto-aim", autoAim ? "ON (not available yet: aim with dpad)" : "off");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }
}