package org.firstinspires.ftc.teamcode.TeleOps;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Constants.FieldConstants;
import org.firstinspires.ftc.teamcode.Constants.RobotConstants;
import org.firstinspires.ftc.teamcode.Constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Subsystems.DyeRotor;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.AutoAim;
import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.Util.AngleUtil;
import org.firstinspires.ftc.teamcode.Util.ShotTable;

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
 *   Y                   odometry backup on/off: robot-centric drive, no hold, manual turret,
 *                       default flywheel speed. Use if the OTOS fails. Long buzz = on, 3 blips = off.
 *                       One buzz = near, two = far.
 *   X                   turret auto-aim on / off (needs the turret encoder)
 *   dpad left / right   turn turret by hand (overrides auto-aim while held)
 *   options / start     reset heading (the way the robot faces now = forward)
 *   share / back (hold) relocalize: robot backed into the corner
 *
 * gamepad2 (only these two):
 *   B                   intake off
 *   A                   intake reverse (stays reversed until turned off or back on)
 *
 * Every loop: read pose -> buttons -> intentions (set states/targets) -> robot.update() -> telemetry.
 * The TeleOp decides WHAT the robot should do; the subsystems decide HOW.
 */
public abstract class MainTeleOp extends OpMode {

    /** NEAR = the hive closer to the audience (y = 54), FAR = the one farther away (y = FIELD - 54). */
    private enum Hive { NEAR, FAR }

    /** Where the robot is, for picking a hive. Shooting is only possible in NEAR or FAR. */
    private enum Zone { NEAR, MIDDLE, FAR }

    protected Robot robot;

    // ---- Read once per loop so every method sees the same pose ----
    private Pose pose;

    // ---- What the driver has chosen (remembered between loops) ----
    private Intake.State intakeMode = Intake.State.OFF;   // set by RB, and by gamepad2 A/B
    private boolean flywheelOn = false;
    private Hive hive = Hive.NEAR;
    private Zone lastZone = null;                          // null = first loop, nothing chosen yet
    private boolean autoAim = false;

    // ---- For buttons that don't have xWasPressed()-style helpers on every SDK version ----
    private boolean lastRightBumper = false;
    private boolean lastResetHeadingButton = false;
    private final ElapsedTime relocalizeHold = new ElapsedTime();
    private boolean relocalizeHeld = false;
    private boolean relocalizeDone = false;

    /** Subclasses say which alliance they are. */
    protected abstract Alliance alliance();

    // Robot turn rate, measured from heading changes (rad/s, CCW+)
    private double omega = 0;
    private double lastHeading = 0;
    private long lastNanos = 0;
    private boolean haveLastHeading = false;
    private static final double OMEGA_SMOOTHING = 0.5;  // 0..1, lower = smoother but slower to react

    private double flywheelTargetTps = ShooterConstants.DEFAULT_TARGET_TPS;
    private double tuningTps = ShooterConstants.DEFAULT_TARGET_TPS;

    private boolean odometryBackup = false;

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
            robot.turret.setAngleRad(PoseStorage.turretAngleRad);
            telemetry.addData("Turret angle from auto", "%.0f°", Math.toDegrees(PoseStorage.turretAngleRad));
            PoseStorage.clear(); // used once; never reuse a stale pose
        } else {
            telemetry.addLine("No pose from auto: assuming the default start spot.");
            robot.driveTrain.setPose(alliance().pose(
                    DriveConstants.DEFAULT_START_X,
                    DriveConstants.DEFAULT_START_Y,
                    DriveConstants.DEFAULT_START_HEADING));
        }

        if (!robot.turret.hasEncoder()) {
            telemetry.addLine("Turret encoder NOT CONNECTED: auto-aim disabled, use dpad.");
        }
        telemetry.addLine("Initialized. Anything marked NOT CONNECTED is missing from the config.");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void loop() {
        pose = robot.driveTrain.getPose();
        updateOmega();

        backupMode();
        drive();
        intake();
        targetHive();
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

        // B wins over everything: stop shooting.
        boolean stop = gamepad1.bWasPressed();
        if (stop) flywheelOn = false;

        double distance = AutoAim.distanceToGoal(pose, hivePose());

        if (ShooterConstants.TUNING_MODE) {
            if (gamepad2.dpadUpWasPressed())   tuningTps += ShooterConstants.TUNING_STEP_TPS;
            if (gamepad2.dpadDownWasPressed()) tuningTps -= ShooterConstants.TUNING_STEP_TPS;
            flywheelTargetTps = tuningTps;
        } else if (ShooterConstants.USE_SHOT_TABLE && !odometryBackup) {
            flywheelTargetTps = ShotTable.flywheelTps(distance);
        } else {
            flywheelTargetTps = ShooterConstants.DEFAULT_TARGET_TPS;
        }

        robot.flywheel.setTarget(flywheelOn ? flywheelTargetTps : 0);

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

    /**
     * Picks the hive automatically when the robot ENTERS a shooting zone, and lets the
     * driver flip it with Y at any time. Because the automatic switch only happens on
     * entering a zone (not every loop), a Y press sticks until the robot drives into
     * the other zone, and nothing flip-flops in the no-shoot middle.
     */
    private void targetHive() {
        if (odometryBackup) return;   // zones need the pose; keep the last target

        Zone zone = zoneOf(pose.y());

        if (zone != lastZone) {
            if (zone == Zone.NEAR) {
                setHive(Hive.NEAR);
            } else if (zone == Zone.FAR) {
                setHive(Hive.FAR);
            } else if (lastZone == null) {
                // First loop and starting in the middle: pick the closer half.
                setHive(pose.y() > RobotConstants.FIELD_WIDTH_IN / 2 ? Hive.FAR : Hive.NEAR);
            }
            // Entering MIDDLE from a zone: keep the current target.
        }
        lastZone = zone;
    }

    private void turret() {
        if (gamepad1.xWasPressed()) {
            autoAim = !autoAim;
            gamepad1.rumble(150);
        }

        boolean canAutoAim = autoAim && robot.turret.hasEncoder() && !odometryBackup;

        // Dpad always wins while held, so the driver can fix a bad aim instantly.
        if (gamepad1.dpad_right) {
            robot.turret.setState(Turret.State.SPIN_CW);
        } else if (gamepad1.dpad_left) {
            robot.turret.setState(Turret.State.SPIN_CCW);
        } else if (canAutoAim) {
            robot.turret.setAimTarget(AutoAim.turretTarget(pose, hivePose()), omega);
            robot.turret.setState(Turret.State.AIM);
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

    // ============================================================ helpers

    /** Changes the target hive and buzzes only if it actually changed. */
    private void setHive(Hive newHive) {
        if (newHive == hive) return;
        hive = newHive;
        // One buzz = near hive, two = far hive, so the driver knows without looking.
        if (hive == Hive.NEAR) gamepad1.rumble(200);
        else gamepad1.rumbleBlips(2);
    }

    private static Zone zoneOf(double y) {
        if (y <= FieldConstants.NEAR_ZONE_MAX_Y) return Zone.NEAR;
        if (y >= FieldConstants.FAR_ZONE_MIN_Y) return Zone.FAR;
        return Zone.MIDDLE;
    }

    /** Field position of the selected hive for our alliance. */
    private Pose hivePose() {
        boolean red = alliance() == Alliance.RED;   // adjust if your Alliance enum is named differently
        if (red) return hive == Hive.FAR ? FieldConstants.RED_FAR  : FieldConstants.RED_NEAR;
        else     return hive == Hive.FAR ? FieldConstants.BLUE_FAR : FieldConstants.BLUE_NEAR;
    }

    /** Robot angular velocity from how much the heading changed since last loop. */
    private void updateOmega() {
        long now = System.nanoTime();
        double heading = pose.heading();
        if (haveLastHeading) {
            double dt = (now - lastNanos) / 1e9;
            if (dt > 0) {
                double raw = AngleUtil.wrap(heading - lastHeading) / dt;  // wrap handles the ±180° jump
                omega += OMEGA_SMOOTHING * (raw - omega);                 // light smoothing for noise
            }
        }
        lastHeading = heading;
        lastNanos = now;
        haveLastHeading = true;
    }

    /** Y: odometry backup. Turns off everything that trusts the pose. */
    private void backupMode() {
        if (!gamepad1.yWasPressed()) return;

        odometryBackup = !odometryBackup;
        robot.driveTrain.setFieldCentric(!odometryBackup);
        robot.driveTrain.setHoldWhenIdle(!odometryBackup);

        if (odometryBackup) {
            robot.driveTrain.unlockHeading();
            gamepad1.rumble(1000);        // one long buzz: backup ON
        } else {
            gamepad1.rumbleBlips(3);      // three blips: back to normal
        }
    }

    // ============================================================ telemetry

    private void showTelemetry() {
        Zone zone = zoneOf(pose.y());

        if (odometryBackup) {
            telemetry.addLine("!! ODOMETRY BACKUP: robot-centric, aim by hand !!");
        }
        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Target hive", "%s  dist %.0f in  %s",
                hive,
                AutoAim.distanceToGoal(pose, hivePose()),
                zone == Zone.MIDDLE ? "-- no shot --" : "IN ZONE");
        telemetry.addData("Flywheel", flywheelOn
                ? (robot.flywheel.atSpeed() ? "READY" : "spinning up...") + String.format(" (%.0f tps)", flywheelTargetTps)
                : "off");
        if (ShooterConstants.TUNING_MODE) {
            telemetry.addData("TUNING", "dist %.1f in  ->  %.0f tps   (gp2 dpad up/down)",
                    AutoAim.distanceToGoal(pose, hivePose()), tuningTps);
        }
        telemetry.addData("Intake", gamepad1.left_bumper ? "OUT (LB held)" : intakeMode.toString());

        if (!autoAim) {
            telemetry.addData("Auto-aim", "off");
        } else if (!robot.turret.hasEncoder()) {
            telemetry.addData("Auto-aim", "ON but NO TURRET ENCODER: aim with dpad");
        } else {
            telemetry.addData("Auto-aim", "ON  err %.1f°", Math.toDegrees(robot.turret.getAimErrorRad()));
        }

        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }
}