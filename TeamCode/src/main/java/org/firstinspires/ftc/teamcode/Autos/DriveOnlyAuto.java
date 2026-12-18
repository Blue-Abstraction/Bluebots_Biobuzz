package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Util.Alliance;
import org.firstinspires.ftc.teamcode.Util.FieldText;
import org.firstinspires.ftc.teamcode.Util.PoseStorage;

/**
 * Drive-only auto: leaves the start and parks. No intake, no shooting, no waiting.
 * BlueDriveOnlyAuto / RedDriveOnlyAuto only choose the alliance.
 *
 * It drives exactly the same route as the main auto (AutoRoute):
 *   START -> corner (COLLECT_1) -> under the hives -> SHOOT_2 -> PARK
 *
 * Uses:
 *   - a backup auto when the mechanisms aren't working;
 *   - checking the paths with the mechanisms off: does the robot sit flush at START, and
 *     does it miss the walls at COLLECT_1 and PARK?
 *
 * The mechanisms are created (so TeleOp's turret angle is saved as usual) but never turned on.
 */
public abstract class DriveOnlyAuto extends OpMode {

    protected abstract Alliance alliance();

    private static final String[] LEG_NAMES = {"to the corner (COLLECT_1)", "under the hives to shooting spot #2", "to park"};

    private Robot robot;
    private Pose start;
    private Path[] route;
    private int leg = -1;                  // -1 until PLAY; route.length once parked
    private final ElapsedTime legTimer = new ElapsedTime();

    // ============================================================
    // INIT: robot must be STILL (the OTOS calibrates).
    // ============================================================
    @Override
    public void init() {
        robot = new Robot(hardwareMap, alliance());

        AutoRoute r = new AutoRoute(alliance());   // the same route as the main auto
        start = r.start;
        route = new Path[]{r.toCollect1, r.underHivesToShoot2, r.toPark};

        robot.driveTrain.setPose(start);
    }

    @Override
    public void init_loop() {
        telemetry.addData("Alliance", "%s, DRIVE ONLY (mechanisms stay off)", alliance());
        telemetry.addData("Place robot at", "(%.1f, %.1f), front facing the %s",
                start.x(), start.y(), FieldText.toward(start.heading()));
        telemetry.addLine("Keep the robot still during INIT.");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    // ============================================================
    // START and LOOP: drive each leg in turn.
    // ============================================================
    @Override
    public void start() {
        startLeg(0);
    }

    @Override
    public void loop() {
        boolean driving = leg >= 0 && leg < route.length;
        boolean legDone = !robot.driveTrain.isBusy()
                || legTimer.seconds() > AutoConstants.PATH_TIMEOUT_SECONDS;
        if (driving && legDone) {
            startLeg(leg + 1);
        }

        robot.update();

        telemetry.addData("Leg", leg < route.length
                ? String.format("%d of %d: %s  (%.1f s)", leg + 1, route.length, LEG_NAMES[leg], legTimer.seconds())
                : "parked");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    // ============================================================
    // STOP: hand the final position to TeleOp, as the other autos do.
    // ============================================================
    @Override
    public void stop() {
        if (robot == null) return;
        if (leg >= 0 && robot.driveTrain.isConnected()) {
            Pose p = robot.driveTrain.getPose();
            PoseStorage.save(p.x(), p.y(), p.heading(), robot.turret.getAngleRad(), alliance());
        }
        robot.stop();
    }

    // ------------------------------ Helpers ------------------------------

    private void startLeg(int i) {
        leg = i;
        legTimer.reset();
        if (i < route.length) robot.driveTrain.followPath(route[i]);
        // After the last leg, Pedro keeps holding the park spot.
    }
}
