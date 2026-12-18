package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Constants.FieldConstants;
import org.firstinspires.ftc.teamcode.Constants.RobotConstants;
import org.firstinspires.ftc.teamcode.Constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Subsystems.DyeRotor;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.AutoAim;
import org.firstinspires.ftc.teamcode.Util.FieldText;
import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.Util.ShotTable;

/**
 * Autonomous, written once. BlueAuto / RedAuto only choose the alliance.
 *
 * THE PLAN (Dec 18; numbers match AutoConstants):
 *   1. start in front of the near hive against the audience wall, front toward the red wall
 *   2. shoot the preload (turret about -90 deg: the hive is to the robot's right)
 *   3. drive forward along the wall into the corner, intaking (front intake first)
 *   4. wait there to collect the pollen
 *   5. drive under the hives to shooting spot #2 (against the far wall)
 *   6. shoot (turret about +90 deg: the hive is to the robot's left)
 *   7. curve into the park box
 * The route itself (spots and paths) is in AutoRoute, shared with DriveOnlyAuto.
 *
 * Structure: a STATE MACHINE. Each Step is something we WAIT for. Every loop, the current
 * step's case asks "is my wait over?". If yes, it starts the next actions and calls goTo().
 * Mechanisms keep running in the background because robot.update() runs them every loop,
 * so the flywheel spins up WHILE the robot drives, and the intake runs WHILE it drives.
 *
 * SHOOTING, like TeleOp:
 *   - at a shooting spot, the turret aims at the hive from where the robot really is;
 *     while driving, it holds the angle planned for the next shot (no whipping around under
 *     the hives, and it's already about right on arrival);
 *   - the flywheel speed comes from the shot table (distance and angle to the hive);
 *   - it fires when the flywheel is at speed AND the turret is on target, or after
 *     SPIN_UP_TIMEOUT_SECONDS (fire anyway, so nothing can freeze the auto).
 */
public abstract class MainAuto extends OpMode {

    private enum Step {
        SHOOT_1_SPIN_UP, SHOOT_1_FEED,                    // 2
        DRIVE_TO_COLLECT_1, COLLECT_1_WAIT,               // 3, 4
        DRIVE_UNDER_HIVES, SHOOT_2_SPIN_UP, SHOOT_2_FEED, // 5, 6
        DRIVE_TO_PARK,                                    // 7
        DONE
    }

    protected abstract Alliance alliance();

    private Robot robot;
    private AutoRoute route;
    private Step step;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private boolean shotTableBroken = false;   // true once the shot table failed; shown on telemetry

    /** Where the next (or current) shot is taken from: the start spot, then shooting spot #2. */
    private Pose nextShot;

    // ============================================================
    // INIT: runs once when INIT is pressed. Robot must be STILL: the OTOS calibrates.
    // ============================================================
    @Override
    public void init() {
        robot = new Robot(hardwareMap, alliance());
        route = new AutoRoute(alliance());   // spots and paths, converted for this alliance
        nextShot = route.start;

        // 1. Pedro must know where the robot was placed, or every path is off by that much.
        robot.driveTrain.setPose(route.start);
    }

    @Override
    public void init_loop() {
        telemetry.addData("Alliance", "%s (plan drawn for %s)", alliance(), AutoConstants.PLAN_ALLIANCE);
        telemetry.addData("Place robot at", "(%.1f, %.1f), front facing the %s",
                route.start.x(), route.start.y(), FieldText.toward(route.start.heading()));
        telemetry.addLine("Turret pointing forward. Keep the robot still during INIT.");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    // ============================================================
    // START: runs once when PLAY is pressed.
    // ============================================================
    @Override
    public void start() {
        // 2. We shoot from the start spot, so the first thing is spinning up.
        robot.flywheel.setTarget(shotTps(route.start, AutoConstants.SHOOT_1_TPS));
        goTo(Step.SHOOT_1_SPIN_UP);
    }

    // ============================================================
    // LOOP: check the current step, then update the whole robot.
    // ============================================================
    @Override
    public void loop() {
        switch (step) {

            // ---------- 2. shoot the preload (from the start spot) ----------
            case SHOOT_1_SPIN_UP:
                updateShotSpeed(AutoConstants.SHOOT_1_TPS);
                if (readyToShoot()) {
                    startFeeding();
                    goTo(Step.SHOOT_1_FEED);
                }
                break;

            case SHOOT_1_FEED:
                if (feedDone()) {
                    stopShooting();
                    nextShot = route.shoot2;                     // turret turns to the next shot's angle
                    robot.intake.setState(Intake.State.IN);      // 3. intake WHILE driving
                    driveTo(route.toCollect1, Step.DRIVE_TO_COLLECT_1);
                }
                break;

            // ---------- 3-4. collect in the corner ----------
            case DRIVE_TO_COLLECT_1:
                if (pathDone()) {
                    goTo(Step.COLLECT_1_WAIT);                   // intake keeps running
                }
                break;

            case COLLECT_1_WAIT:
                if (stepTimer.seconds() > AutoConstants.COLLECT_WAIT_SECONDS) {
                    robot.intake.setState(Intake.State.OFF);
                    robot.flywheel.setTarget(shotTps(route.shoot2, AutoConstants.SHOOT_2_TPS));   // spin up WHILE driving
                    driveTo(route.underHivesToShoot2, Step.DRIVE_UNDER_HIVES);   // 5.
                }
                break;

            // ---------- 5-6. under the hives, then shoot from spot #2 ----------
            case DRIVE_UNDER_HIVES:
                if (pathDone()) {
                    goTo(Step.SHOOT_2_SPIN_UP);
                }
                break;

            case SHOOT_2_SPIN_UP:
                updateShotSpeed(AutoConstants.SHOOT_2_TPS);
                if (readyToShoot()) {
                    startFeeding();
                    goTo(Step.SHOOT_2_FEED);
                }
                break;

            case SHOOT_2_FEED:
                if (feedDone()) {
                    stopShooting();
                    driveTo(route.toPark, Step.DRIVE_TO_PARK);   // 7.
                }
                break;

            // ---------- 7. park ----------
            case DRIVE_TO_PARK:
                if (pathDone()) {
                    goTo(Step.DONE);
                }
                break;

            case DONE:
            default:
                break;   // Pedro holds the robot at the park spot
        }

        aimTurret();

        // One call: bulk read -> Pedro + every subsystem -> hardware writes.
        robot.update();

        telemetry.addData("Step", "%s  (%.1f s)", step, stepTimer.seconds());
        Pose pose = robot.driveTrain.getPose();
        Pose hive = hiveFor(nextShot);
        telemetry.addData("Shot", "%s hive, %.0f in, %.0f deg off straight-on, flywheel %.0f tps%s",
                hive == FieldConstants.RED_NEAR || hive == FieldConstants.BLUE_NEAR ? "NEAR" : "FAR",
                AutoAim.distanceToGoal(pose, hive), AutoAim.angleOffOpeningDeg(pose, hive),
                robot.flywheel.getTarget(),
                shotTableBroken ? "  (SHOT TABLE BROKEN: a row's distance and speed lists differ; using fixed speed)" : "");
        telemetry.addData("Aim", aiming()
                ? String.format("error %.1f deg", Math.toDegrees(robot.turret.getAimErrorRad()))
                : "off (no turret encoder, no OTOS, or AIM_TURRET is false)");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    // ============================================================
    // STOP: runs when the 30 seconds end (or STOP is pressed).
    // ============================================================
    @Override
    public void stop() {
        if (robot == null) return;
        // Hand the final position to TeleOp, but only if the auto actually ran (step is set by
        // start()) and Pedro was tracking it. INIT then STOP without running saves nothing.
        if (step != null && robot.driveTrain.isConnected()) {
            Pose p = robot.driveTrain.getPose();
            PoseStorage.save(p.x(), p.y(), p.heading(), robot.turret.getAngleRad(), alliance());
        }
        robot.stop();
    }

    // ------------------------------ Helpers ------------------------------

    private void goTo(Step next) {
        step = next;
        stepTimer.reset();   // every step gets a fresh timer
    }

    /** Start a path and move to the step that waits for it. */
    private void driveTo(Path path, Step next) {
        robot.driveTrain.followPath(path);
        goTo(next);
    }

    /** A path step is done when Pedro finishes it, or when it has taken too long. */
    private boolean pathDone() {
        return !robot.driveTrain.isBusy()
                || stepTimer.seconds() > AutoConstants.PATH_TIMEOUT_SECONDS;
    }

    /**
     * Ready to shoot: flywheel at speed AND turret on the hive (if it's aiming),
     * or it's taken too long (shoot anyway).
     */
    private boolean readyToShoot() {
        boolean aimed = !aiming()
                || Math.abs(robot.turret.getAimErrorRad()) < Math.toRadians(AutoConstants.AIM_READY_DEG);
        return (robot.flywheel.atSpeed() && aimed)
                || stepTimer.seconds() > AutoConstants.SPIN_UP_TIMEOUT_SECONDS;
    }

    // ------------------------------ Aiming ------------------------------

    /** Aiming needs the setting on, a turret encoder, and Pedro tracking the robot. */
    private boolean aiming() {
        return AutoConstants.AIM_TURRET && robot.turret.hasEncoder() && robot.driveTrain.isConnected();
    }

    /**
     * Every loop. At a shooting spot: aim at the hive from where the robot really is.
     * Driving: hold the angle planned for the next shot (from its spot), so the turret doesn't
     * whip around while the robot passes under the hives. Headings don't change, so turn rate = 0.
     */
    private void aimTurret() {
        if (!aiming()) {
            robot.turret.setState(Turret.State.OFF);
            return;
        }
        Pose hive = hiveFor(nextShot);
        boolean atShootingSpot = step == Step.SHOOT_1_SPIN_UP || step == Step.SHOOT_1_FEED
                || step == Step.SHOOT_2_SPIN_UP || step == Step.SHOOT_2_FEED;
        Pose from = atShootingSpot ? robot.driveTrain.getPose() : nextShot;
        robot.turret.setAimTarget(AutoAim.turretTarget(from, hive), 0);
        robot.turret.setState(Turret.State.AIM);
    }

    /**
     * The hive to shoot at from this spot: the one on its half of the field. At the shooting
     * spots this is the same hive TeleOp picks from its NEAR / FAR zones.
     */
    private Pose hiveFor(Pose robotPose) {
        boolean far = robotPose.y() > RobotConstants.FIELD_WIDTH_IN / 2;
        if (alliance().isRed()) return far ? FieldConstants.RED_FAR : FieldConstants.RED_NEAR;
        return far ? FieldConstants.BLUE_FAR : FieldConstants.BLUE_NEAR;
    }

    // ------------------------------ Flywheel speed ------------------------------

    /**
     * Flywheel speed for a shot from this spot: the shot table, like TeleOp.
     * The fixed speed is used if the table is turned off, or broken (so a typo can't crash the auto).
     */
    private double shotTps(Pose from, double fixedTps) {
        if (!ShooterConstants.USE_SHOT_TABLE || shotTableBroken) return fixedTps;
        try {
            return ShotTable.flywheelTps(from, hiveFor(nextShot));
        } catch (RuntimeException e) {
            shotTableBroken = true;
            return fixedTps;
        }
    }

    /** While waiting to fire, fine-tune the speed for where the robot actually stopped. */
    private void updateShotSpeed(double fixedTps) {
        if (robot.driveTrain.isConnected()) {
            robot.flywheel.setTarget(shotTps(robot.driveTrain.getPose(), fixedTps));
        }
    }

    private boolean feedDone() {
        return stepTimer.seconds() > AutoConstants.FEED_SECONDS;
    }

    /** ASSUMPTION: the dye rotor is what pushes balls into the flywheel. Change these two if not. */
    private void startFeeding() {
        robot.dyeRotor.setState(DyeRotor.State.SPIN);
    }

    private void stopFeeding() {
        robot.dyeRotor.setState(DyeRotor.State.OFF);
    }

    /** Done firing: stop feeding and let the flywheel coast down until the next shot. */
    private void stopShooting() {
        stopFeeding();
        robot.flywheel.setTarget(0);
    }
}
