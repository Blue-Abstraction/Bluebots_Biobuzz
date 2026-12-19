package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.Util.Alliance;

/**
 * The auto's route for one alliance: the spots, and the three paths between them.
 * MainAuto and DriveOnlyAuto both use this, so they always drive exactly the same route.
 * The numbers are in AutoConstants, written for PLAN_ALLIANCE and converted here.
 *
 *   start --toCollect1--> corner --underHivesToShoot2--> shooting spot #2 --toPark--> park
 */
public final class AutoRoute {

    public final Pose start, collect1, shoot2, park;

    /** Start -> corner: straight along the audience wall. */
    public final Path toCollect1;

    /**
     * Corner -> shooting spot #2: a curve back into line with the hives (one control point),
     * then straight up under them to the far wall. Two pieces joined into one path, so the
     * robot doesn't stop in between.
     */
    public final Path underHivesToShoot2;

    /**
     * Shooting spot #2 -> park: straight down from the far wall first (clear of the flower beside
     * shooting spot #2), then a curve left above the hive and down along the red wall into the park box.
     */
    public final Path toPark;

    /**
     * Start -> park, for the audience-side park auto: one curve with two control points, along the
     * audience wall and up between the red-wall flower and the near hive (not under the hives).
     */
    public final Path audienceToPark;

    public AutoRoute(Alliance alliance) {
        start = plan(alliance, AutoConstants.START_X, AutoConstants.START_Y, AutoConstants.START_HEADING_DEG);
        collect1 = plan(alliance, AutoConstants.COLLECT_1_X, AutoConstants.COLLECT_1_Y, AutoConstants.COLLECT_1_HEADING_DEG);
        shoot2 = plan(alliance, AutoConstants.SHOOT_2_X, AutoConstants.SHOOT_2_Y, AutoConstants.SHOOT_2_HEADING_DEG);
        park = plan(alliance, AutoConstants.PARK_X, AutoConstants.PARK_Y, AutoConstants.PARK_HEADING_DEG);

        // Control points only bend the curves; the robot doesn't pass through them.
        double heading = AutoConstants.SHOOT_2_HEADING_DEG;
        Pose underHiveControl = plan(alliance, AutoConstants.UNDER_HIVE_CONTROL_X, AutoConstants.UNDER_HIVE_CONTROL_Y, heading);
        Pose underHiveStart = plan(alliance, AutoConstants.SHOOT_2_X, AutoConstants.UNDER_HIVE_START_Y, heading);
        Pose parkDrop = plan(alliance, AutoConstants.SHOOT_2_X, AutoConstants.PARK_DROP_Y, heading);
        Pose parkControl = plan(alliance, AutoConstants.PARK_CONTROL_X, AutoConstants.PARK_CONTROL_Y, heading);

        // .linear(a, b) turns the robot from a's heading to b's during the drive; all headings
        // are the same here, so it simply keeps facing the far wall.
        toCollect1 = line(start, collect1).linear(start, collect1);
        underHivesToShoot2 = path(
                curve(collect1, underHiveControl, underHiveStart).linear(collect1, underHiveStart),
                line(underHiveStart, shoot2).linear(underHiveStart, shoot2));
        Pose audienceControl1 = plan(alliance, AutoConstants.AUDIENCE_PARK_CONTROL_1_X, AutoConstants.AUDIENCE_PARK_CONTROL_1_Y, heading);
        Pose audienceControl2 = plan(alliance, AutoConstants.AUDIENCE_PARK_CONTROL_2_X, AutoConstants.AUDIENCE_PARK_CONTROL_2_Y, heading);
        audienceToPark = curve(start, audienceControl1, audienceControl2, park).linear(start, park);
        toPark = path(
                line(shoot2, parkDrop).linear(shoot2, parkDrop),
                curve(parkDrop, parkControl, park).linear(parkDrop, park));
    }

    /** A position from the paper plan, converted to this alliance's side. */
    private static Pose plan(Alliance alliance, double x, double y, double headingDeg) {
        return alliance.fromPlan(AutoConstants.PLAN_ALLIANCE, new Pose(x, y, Math.toRadians(headingDeg)));
    }
}
