package org.firstinspires.ftc.teamcode.Subsystems;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants.DriveConstants;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.FieldText;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * The drivetrain, run by Pedro's Follower: driver control in TeleOp, paths in auto.
 *
 * TeleOp:  drive(forward, strafeRight, turnClockwise) every loop. Field-centric by default:
 *          stick forward = away from your drivers, whichever way the robot faces.
 *          Sticks released and robot stopped -> it holds its position (DriveConstants.HOLD_WHEN_IDLE).
 * Auto:    followPath(path), then wait for isBusy() to turn false.
 * Both:    setPose() tells Pedro where the robot is; getPose() asks.
 *
 * If pedro/Constants.create() fails (TUNED is false, or a drive motor / the OTOS is missing
 * from the configuration), this shows NOT CONNECTED and does nothing, instead of crashing.
 */
public class DriveTrain implements Subsystem {
    private final Follower follower;     // null if Pedro couldn't start
    private final String setupError;
    private final Alliance alliance;

    // Driver intent, in OUR convention: +strafe = right, +turn = clockwise.
    private double forward, strafe, turn;
    private boolean fieldCentric = true;
    private boolean holdWhenIdle = true;      // TeleOp turns this off in odometry backup mode
    private boolean driverInControl = false;  // false in auto: the path drives
    private final ElapsedTime rampTimer = new ElapsedTime();

    public DriveTrain(HardwareMap hw, Alliance alliance) {
        this.alliance = alliance;
        Follower f = null;
        String err = null;
        try {
            f = Constants.create(hw);
            if (f == null) err = "TUNED is false in pedro/Constants";
        } catch (RuntimeException e) {
            // Pedro uses hardwareMap.get(), which throws if a drive motor or the OTOS
            // is missing from the configuration. Report it instead of crashing the OpMode.
            err = e.getMessage();
        }
        follower = f;
        setupError = err;
    }

    // =============================== TeleOp ===============================

    /** +forward = forward, +strafeRight = right, +turnClockwise = clockwise. Call every loop. */
    public void drive(double forward, double strafeRight, double turnClockwise) {
        // Optional ramp (DriveConstants.STICK_RAMP_PER_SEC): limits how fast the robot speeds up and
        // slows down, so a tall robot rocks less. Turning isn't ramped.
        double dt = rampTimer.seconds();
        rampTimer.reset();
        double maxStep = DriveConstants.STICK_RAMP_PER_SEC > 0
                ? DriveConstants.STICK_RAMP_PER_SEC * dt
                : Double.POSITIVE_INFINITY;

        this.forward = rampToward(this.forward, deadband(forward), maxStep);
        this.strafe = rampToward(this.strafe, deadband(strafeRight), maxStep);
        this.turn = deadband(turnClockwise);
        driverInControl = true;
    }

    public void setFieldCentric(boolean on) {
        fieldCentric = on;
    }

    /** Position hold needs good odometry; TeleOp turns it off in backup mode. */
    public void setHoldWhenIdle(boolean on) {
        holdWhenIdle = on;
    }

    /**
     * Options button: the driver points the robot straight AWAY FROM THE DRIVERS and presses it.
     * The heading becomes this alliance's "away from drivers" heading, so field-centric is right again.
     */
    public void resetHeading() {
        if (follower == null) return;
        follower.setHeading(alliance.driverForwardHeading());
        forgetHoldTarget();
    }

    // ======================= Position (TeleOp + auto) =======================

    /** "The robot's center is HERE, facing THIS way." */
    public void setPose(Pose pose) {
        if (follower == null) return;
        follower.setPose(pose);
        forgetHoldTarget();
    }

    public Pose getPose() {
        return follower == null ? Pose.zero() : follower.pose();
    }

    /** Autonomous: run a path. robot.update() keeps it going. */
    public void followPath(Path path) {
        if (follower == null) return;
        follower.follow(path);
        driverInControl = false;
    }

    /** True while a path is running (auto waits on this). */
    public boolean isBusy() {
        return follower != null && follower.isBusy();
    }

    // =============================== Loop ===============================

    @Override
    public void periodic() {
        if (follower == null) return;

        if (driverInControl) {
            // Pedro's convention is +strafe = LEFT and +turn = COUNTERCLOCKWISE: the opposite of ours.
            // Converting here, in ONE place, means TeleOp never has to think about it.
            DrivePowers powers = new DrivePowers(forward, -strafe, -turn);

            if (fieldCentric) {
                powers = ManualDrive.fieldCentric(powers, follower.pose().heading(),
                        -alliance.driverForwardHeading());
            }

            if (DriveConstants.HOLD_WHEN_IDLE && holdWhenIdle) {
                driveOrHold(powers);
            } else {
                follower.manual(powers);
            }
        }

        // Exactly once per loop: update odometry, then drive in whatever mode the follower is in
        // (manual, hold, or following a path).
        follower.update();
    }

    /**
     * Pedro's ManualDrive.driveOrHold, but holding WITH the hold scaling from pedro/Constants
     * (HOLD_HEADING_SCALING / HOLD_TRANSLATIONAL_SCALING). Without the scaling, holding shook.
     */
    private void driveOrHold(DrivePowers powers) {
        boolean input = Math.abs(powers.forward()) > 0.1
                || Math.abs(powers.strafe()) > 0.1
                || Math.abs(powers.turn()) > 0.1;
        if ((follower.manual() || follower.idle())
                && !input
                && follower.velocity().toVector2D().magnitude() < 0.2) {
            follower.hold(follower.pose(), true);   // sticks released and stopped: hold here
        } else if (input || follower.manual()) {
            follower.manual(powers);
        }
    }

    /**
     * After the robot's believed position or heading jumps (Options, relocalize), the old hold
     * target is in the old numbers, so holding would drive the robot "back" to it. Switch to
     * manual with zero power; the next loop holds again at the NEW position.
     * Never interrupts a path that's being followed.
     */
    private void forgetHoldTarget() {
        if (!follower.following()) follower.manual(new DrivePowers(0, 0, 0));
    }

    @Override
    public void stop() {
        forward = strafe = turn = 0;
        if (follower != null) {
            follower.stop();
            follower.drivetrain.stop();
        }
    }

    @Override
    public void addTelemetry(Telemetry t) {
        if (follower == null) {
            t.addData("Drive", "NOT CONNECTED: " + setupError);
            return;
        }
        Pose p = follower.pose();
        t.addData("Pose", "x %.1f  y %.1f in   heading %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        // In words, so it's easy to check from anywhere: does this match where the robot really faces?
        t.addData("Facing", FieldText.toward(p.heading()));
        Velocity v = follower.velocity();
        if (Math.hypot(v.vx, v.vy) > 5) {
            t.addData("Moving toward", FieldText.toward(Math.atan2(v.vy, v.vx)));
        }
        t.addData("Drive", "%s, %s", follower.mode(), fieldCentric ? "field-centric" : "robot-centric");
    }

    @Override
    public boolean isConnected() {
        return follower != null;
    }

    private static double deadband(double v) {
        return Math.abs(v) < DriveConstants.STICK_DEADBAND ? 0 : v;
    }

    /** Move from current toward target by at most maxStep. */
    private static double rampToward(double current, double target, double maxStep) {
        double change = target - current;
        if (Math.abs(change) <= maxStep) return target;
        return current + Math.signum(change) * maxStep;
    }
}
