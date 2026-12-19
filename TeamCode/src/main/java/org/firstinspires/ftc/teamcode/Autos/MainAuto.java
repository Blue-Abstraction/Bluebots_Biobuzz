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
 *   1. start in front of the near hive, FRONT toward the audience wall (MAIN_AUTO_HEADING_DEG)
 *   2. shoot the preload (turret about 180 deg: the hive is behind the robot)
 *   3. drive sideways along the wall into the corner, intaking (right intake first)
 *   4. wait there to collect the pollen
 *   5. drive under the hives to shooting spot #2 (against the far wall)
 *   6. shoot (turret about 0 deg: the hive is straight ahead)
 *   7. curve into the park box
 * The route itself (spots and paths) is in AutoRoute, shared with DriveOnlyAuto.
 *
 * Structure: a STATE MACHINE. Each Step is something we WAIT for. Every loop, the current
 * step's case asks "is my wait over?". If yes, it starts the next actions and calls goTo().
 * Mechanisms keep running in the background because robot.update() runs them every loop,
 * so the flywheel spins up WHILE the robot drives, and the intake runs WHILE it drives.
 * INTAKE: with AutoConstants.INTAKE_WHOLE_AUTO (the default), the intake runs the whole auto;
 * otherwise only on the way into the corner and during the wait there.
 *
 * SHOOTING, like TeleOp:
 *   - at a shooting spot, the turret aims at the hive from where the robot really is;
 *     while driving, it holds the angle planned for the next shot (no whipping around under
 *     the hives, and it's already about right on arrival);
 *   - the flywheel speed comes from the shot table (distance and angle to the hive);
 *   - it starts firing once the flywheel has been at speed for SPIN_UP_SETTLE_SECONDS AND the
 *     turret is on target, or after SPIN_UP_TIMEOUT_SECONDS (fire anyway, so nothing can freeze
 *     the auto);
 *   - it pauses before every ball until the flywheel is back at speed, and backs the dye rotor
 *     up if it gets stuck (see "feeding, with pauses" in AutoConstants).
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

    /**
     * Which auto this is:
     *   FULL           shoot the preload, corner, under the hives, shoot again, park (Red / Blue Auto)
     *   AUDIENCE_PARK  PARK ONLY: one curve from the main start spot into the park box, not under the hives
     *   FAR_PARK       PARK ONLY: starts in the far / red-wall corner, straight down into the park box
     * The park autos don't shoot: the flywheel and dye rotor stay off and the turret doesn't move.
     */
    protected enum Plan { FULL, AUDIENCE_PARK, FAR_PARK }

    /** The full auto unless a subclass says otherwise. */
    protected Plan plan() {
        return Plan.FULL;
    }

    /** Where the robot is placed: the far corner for FAR_PARK, otherwise the main start spot. */
    private Pose startPose() {
        return plan() == Plan.FAR_PARK ? route.farCornerStart : route.start;
    }


    private Robot robot;
    private AutoRoute route;
    private Step step;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private boolean shotTableBroken = false;   // true once the shot table failed; shown on telemetry

    /** Where the next (or current) shot is taken from: the start spot, then shooting spot #2. */
    private Pose nextShot;

    // Feeding with pauses (see AutoConstants). Kept between loops.
    private final ElapsedTime atSpeedTimer = new ElapsedTime();   // how long the flywheel has been at speed
    private boolean wasAtSpeed = false;
    private final ElapsedTime feedPhaseTimer = new ElapsedTime(); // time turning forward, reversing, or paused
    private boolean rotorOn = false;            // turning forward
    private boolean unsticking = false;         // turning backward to free a stuck ball
    private boolean turnStartedAtSpeed = false; // only then does a flywheel slowdown mean "a ball went in"
    private boolean feedFinished = false;
    private int ballsThisShot = 0;
    private double turnSinceBall = 0;           // forward turning (s) since the last ball, before this turn
    // Stuck on a ball (see "dye rotor stuck" in AutoConstants)
    private double checkStartPhase = 0;
    private int checkStartTicks = 0;
    private int lastCheckTicks = -1;            // how far it turned in the last check (telemetry)
    private int unsticks = 0;                   // tries this shot
    private int totalUnsticks = 0;              // tries this auto (telemetry)
    private boolean dyeStartRead = false;       // encoder: first reading taken
    private int dyeStartTicks = 0;
    private boolean dyeEncoderCounting = false; // the encoder has changed at least once

    // ============================================================
    // INIT: runs once when INIT is pressed. Robot must be STILL: the OTOS calibrates.
    // ============================================================
    @Override
    public void init() {
        robot = new Robot(hardwareMap, alliance());
        // Spots and paths, converted for this alliance. The main auto faces the audience
        // (MAIN_AUTO_HEADING_DEG); the park autos face the far wall (PARK_AUTOS_HEADING_DEG).
        route = new AutoRoute(alliance(), plan() == Plan.FULL
                ? AutoConstants.MAIN_AUTO_HEADING_DEG : AutoConstants.PARK_AUTOS_HEADING_DEG);
        nextShot = startPose();

        // 1. Pedro must know where the robot was placed, or every path is off by that much.
        robot.driveTrain.setPose(startPose());
    }

    @Override
    public void init_loop() {
        telemetry.addData("Alliance", "%s (plan drawn for %s), auto: %s", alliance(), AutoConstants.PLAN_ALLIANCE, plan());
        Pose start = startPose();
        telemetry.addData("Place robot at", "(%.1f, %.1f), front facing the %s",
                start.x(), start.y(), FieldText.toward(start.heading()));
        telemetry.addLine("Turret pointing forward. Keep the robot still during INIT.");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    // ============================================================
    // START: runs once when PLAY is pressed.
    // ============================================================
    @Override
    public void start() {
        if (plan() != Plan.FULL) {   // park autos: no shooting, just drive into the park box
            if (AutoConstants.INTAKE_WHOLE_AUTO) robot.intake.setState(Intake.State.IN);
            driveTo(plan() == Plan.AUDIENCE_PARK ? route.audienceToPark : route.farCornerToPark,
                    Step.DRIVE_TO_PARK);
            return;
        }
        // 2. We shoot from the start spot, so the first thing is spinning up.
        robot.flywheel.setTarget(shotTps(startPose(), AutoConstants.SHOOT_1_TPS));
        if (AutoConstants.INTAKE_WHOLE_AUTO) robot.intake.setState(Intake.State.IN);   // on until the end
        goTo(Step.SHOOT_1_SPIN_UP);
    }

    // ============================================================
    // LOOP: check the current step, then update the whole robot.
    // ============================================================
    @Override
    public void loop() {
        trackFlywheelSteady();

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
                updateFeeding();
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
                    if (!AutoConstants.INTAKE_WHOLE_AUTO) robot.intake.setState(Intake.State.OFF);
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
                updateFeeding();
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
        watchDyeEncoder();

        telemetry.addData("Step", "%s  (%.1f s)", step, stepTimer.seconds());
        if (step == Step.SHOOT_1_FEED || step == Step.SHOOT_2_FEED) {
            telemetry.addData("Feeding", "%s, ball %d of %d, turned %s ticks in the last check%s",
                    unsticking ? "STUCK: reversing" : rotorOn ? "turning"
                            : (robot.flywheel.atSpeed() ? "pause" : "pause, waiting for flywheel"),
                    ballsThisShot, AutoConstants.BALLS_PER_SHOT,
                    lastCheckTicks < 0 ? "-" : String.valueOf(lastCheckTicks),
                    dyeEncoderCounting ? "" : "  (dye encoder not counting: stuck check off)");
        }
        if (totalUnsticks > 0) {
            telemetry.addData("Dye rotor stuck", "%d time(s) this auto, reversed to free it", totalUnsticks);
        }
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
     * Ready to shoot: flywheel steadily at speed (SPIN_UP_SETTLE_SECONDS in a row) AND turret on
     * the hive (if it's aiming), or it's taken too long (shoot anyway).
     */
    private boolean readyToShoot() {
        boolean aimed = !aiming()
                || Math.abs(robot.turret.getAimErrorRad()) < Math.toRadians(AutoConstants.AIM_READY_DEG);
        boolean steady = wasAtSpeed && atSpeedTimer.seconds() >= AutoConstants.SPIN_UP_SETTLE_SECONDS;
        return (steady && aimed)
                || stepTimer.seconds() > AutoConstants.SPIN_UP_TIMEOUT_SECONDS;
    }

    /** Every loop: restart the "at speed" timer whenever the flywheel gets (back) to speed. */
    private void trackFlywheelSteady() {
        boolean now = robot.flywheel.atSpeed();
        if (now && !wasAtSpeed) atSpeedTimer.reset();
        wasAtSpeed = now;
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
        if (!aiming() || plan() != Plan.FULL) {   // park autos don't shoot: turret stays put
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

    // ------------------------------ Feeding, with pauses ------------------------------

    /** Start a shot's feeding: the dye rotor starts turning right away (readyToShoot already waited). */
    private void startFeeding() {
        ballsThisShot = 0;
        turnSinceBall = 0;
        unsticks = 0;
        feedFinished = false;
        startTurning();
    }

    /**
     * Every loop while feeding.
     * Turning: a ball hit the flywheel (it slowed) -> pause. Turned FEED_EMPTY_SECONDS without a
     *   ball -> empty, done. Every DYE_STUCK_WINDOW_SECONDS: barely moved -> stuck, turn backward.
     * Reversing: after DYE_UNSTICK_SECONDS, forward again.
     * Paused: after FEED_PAUSE_SECONDS once the flywheel is back at speed (or after
     *   FEED_RECOVER_TIMEOUT_SECONDS, so a flywheel that never recovers can't freeze the auto),
     *   turn again for the next ball.
     */
    private void updateFeeding() {
        if (feedFinished) return;
        double phase = feedPhaseTimer.seconds();

        if (unsticking) {
            if (phase >= AutoConstants.DYE_UNSTICK_SECONDS) {
                unsticking = false;
                startTurning();
            }
            return;
        }

        if (rotorOn) {
            if (turnStartedAtSpeed && !robot.flywheel.atSpeed()) {   // a ball went in
                ballsThisShot++;
                stopFeeding();                                       // pause
                turnSinceBall = 0;                                   // (after stopFeeding, which adds this turn)
                if (ballsThisShot >= AutoConstants.BALLS_PER_SHOT) feedFinished = true;
                return;
            }
            if (turnSinceBall + phase >= AutoConstants.FEED_EMPTY_SECONDS) {   // nothing came out: empty
                stopFeeding();
                feedFinished = true;
                return;
            }
            if (phase - checkStartPhase >= AutoConstants.DYE_STUCK_WINDOW_SECONDS) {
                int turned = Math.abs(robot.dyeRotor.getPosition() - checkStartTicks);
                lastCheckTicks = turned;
                boolean stuck = AutoConstants.DYE_STUCK_CHECK && dyeEncoderCounting
                        && turned < AutoConstants.DYE_STUCK_TICKS
                        && unsticks < AutoConstants.DYE_MAX_UNSTICKS_PER_SHOT;
                if (stuck) {
                    startUnstick();
                    return;
                }
                checkStartPhase = phase;
                checkStartTicks = robot.dyeRotor.getPosition();
            }
            return;
        }

        // Paused.
        boolean recovered = phase >= AutoConstants.FEED_PAUSE_SECONDS && robot.flywheel.atSpeed();
        boolean gaveUp = phase >= AutoConstants.FEED_RECOVER_TIMEOUT_SECONDS;
        if (recovered || gaveUp) startTurning();
    }

    /** Done after the last ball or when empty, or when this shot has taken too long. */
    private boolean feedDone() {
        return feedFinished || stepTimer.seconds() > AutoConstants.FEED_TIMEOUT_SECONDS;
    }

    /** ASSUMPTION: the dye rotor is what pushes balls into the flywheel. */
    private void startTurning() {
        turnStartedAtSpeed = robot.flywheel.atSpeed();
        rotorOn = true;
        feedPhaseTimer.reset();
        checkStartPhase = 0;
        checkStartTicks = robot.dyeRotor.getPosition();
        robot.dyeRotor.setState(DyeRotor.State.SPIN);
    }

    /** Stuck on a ball: turn backward for DYE_UNSTICK_SECONDS (then updateFeeding goes forward again). */
    private void startUnstick() {
        turnSinceBall += feedPhaseTimer.seconds();
        turnSinceBall = Math.max(0, turnSinceBall - AutoConstants.DYE_STUCK_WINDOW_SECONDS);   // stuck time isn't "empty"
        rotorOn = false;
        unsticking = true;
        unsticks++;
        totalUnsticks++;
        feedPhaseTimer.reset();
        robot.dyeRotor.setState(DyeRotor.State.REVERSE);
    }

    private void stopFeeding() {
        if (rotorOn) turnSinceBall += feedPhaseTimer.seconds();
        unsticking = false;
        rotorOn = false;
        feedPhaseTimer.reset();
        robot.dyeRotor.setState(DyeRotor.State.OFF);
    }

    /** Every loop: has the dye rotor's encoder ever changed? If never, it isn't plugged in. */
    private void watchDyeEncoder() {
        int ticks = robot.dyeRotor.getPosition();
        if (!dyeStartRead) {
            dyeStartRead = true;
            dyeStartTicks = ticks;
        } else if (ticks != dyeStartTicks) {
            dyeEncoderCounting = true;
        }
    }

    /** Done firing: stop feeding and let the flywheel coast down until the next shot. */
    private void stopShooting() {
        stopFeeding();
        robot.flywheel.setTarget(0);
    }
}
