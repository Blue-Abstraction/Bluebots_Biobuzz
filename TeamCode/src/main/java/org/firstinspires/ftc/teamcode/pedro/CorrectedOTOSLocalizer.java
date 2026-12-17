package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Constants.HardwareNames;

import java.util.ArrayDeque;

/**
 * OTOS localizer that does the mount-angle and offset math in OUR code instead of on the chip,
 * and removes the chip's heading DRIFT.
 *
 * Mount angle and offset: our OTOS accepts its scalars but ignores its offset settings (Drive Test
 * showed the chip's offset staying at 0 whatever we sent). So the chip is told "no offset", and
 * this class:
 *   1. turns the chip's readings by MOUNT_ANGLE, so "forward" on the robot is +x, and
 *   2. moves the result from where the OTOS sits to the robot's CENTER, using OFFSET_X/Y.
 *
 * Heading drift: the chip's gyro slowly creeps (we measured about 0.1 deg/s with the robot
 * sitting still). The OTOS sits about 10 in from the center, so a REAL turn always moves its
 * camera. So when the camera hasn't moved for STILL_SECONDS, any heading change is drift:
 *   - while still, that change is thrown away (after a short wait, GUARD_SECONDS), and the
 *     drift RATE is learned from it;
 *   - while moving, the learned rate is subtracted.
 * The chip also uses its drifted heading to add up x/y, so moves are turned back by the drift
 * removed so far. Turn it off with Constants.OTOS_DRIFT_CORRECTION = false.
 *
 *   mountAngleRad  turns the readings; check: push forward -> x goes UP, y stays ~0
 *   offsetX/Y      where the OTOS is, from the robot's center, in inches:
 *                  x = forward (+) / back (-), y = left (+) / right (-)
 */
public class CorrectedOTOSLocalizer implements Localizer {

    // ---- Drift detection ----
    /** "Still" = the camera stayed within this many inches (a real turn moves it 0.05 in per 0.3 deg)... */
    private static final double STILL_RADIUS_IN = 0.05;
    /** ...for this long, so the robot has settled after stopping. */
    private static final double STILL_SECONDS = 0.5;
    /**
     * Heading changes wait this long before they count as drift. When the robot starts to turn,
     * the first moment happens before the camera has moved 0.05 in; waiting means those changes
     * are still known to be real when the camera does move.
     */
    private static final double GUARD_SECONDS = 0.3;
    /** Drift never turns the heading this fast; faster = a real turn (like the robot being lifted and turned). */
    private static final double MAX_DRIFT_RAD_PER_SEC = Math.toRadians(2.0);
    private static final double MIN_REAL_TURN_RAD = Math.toRadians(0.02);   // above sensor noise
    /** A learned rate above this means something is wrong; it's capped here. */
    private static final double MAX_LEARNED_RATE_RAD_PER_SEC = Math.toRadians(1.0);
    /** How quickly the learned drift rate follows new still periods (seconds to mostly settle). */
    private static final double RATE_SETTLE_SECONDS = 5.0;
    /** A gap longer than this between loops is a pause, not a loop: it's not used for learning. */
    private static final double MAX_DT_SECONDS = 0.2;

    private final SparkFunOTOS otos;
    private final double mountAngleRad;
    private final double offsetX, offsetY;
    private final boolean driftCorrection;

    // Field heading = chip heading - drift removed + headingOffset (set by setPose).
    private double headingOffset;
    private double driftRemovedRad = 0;        // since the last setPose
    private double totalDriftRemovedRad = 0;   // since INIT, for telemetry
    private double driftRateRadPerSec = 0;     // learned while still; kept across setPose

    // Where the OTOS itself is, in field inches; and the chip's last reading.
    private double sensorX, sensorY;
    private double lastChipX, lastChipY, lastChipH;
    private long lastNanos;

    // Stillness: where the camera was when it last stopped, and since when.
    private double anchorX, anchorY;
    private long anchorNanos;
    private boolean still = false;
    /** Heading changes from still moments, waiting GUARD_SECONDS: {nanos, change, dt, already removed}. */
    private final ArrayDeque<double[]> waiting = new ArrayDeque<>();

    private MotionState state;

    public CorrectedOTOSLocalizer(HardwareMap hardwareMap, double linearScalar, double angularScalar,
                                  double mountAngleRad, double offsetX, double offsetY,
                                  boolean driftCorrection) {
        this.mountAngleRad = mountAngleRad;
        this.offsetX = offsetX;
        this.offsetY = offsetY;
        this.driftCorrection = driftCorrection;

        otos = hardwareMap.get(SparkFunOTOS.class, HardwareNames.OTOS);
        otos.setLinearUnit(DistanceUnit.INCH);
        otos.setAngularUnit(AngleUnit.RADIANS);
        otos.setOffset(new SparkFunOTOS.Pose2D(0, 0, 0));   // we do the offset ourselves
        otos.setLinearScalar(linearScalar);
        otos.setAngularScalar(angularScalar);
        otos.calibrateImu();      // robot must be still
        otos.resetTracking();

        setPose(new Pose(0, 0, 0));
    }

    /** "The robot's center is HERE, facing THIS way." */
    @Override
    public void setPose(Pose pose) {
        SparkFunOTOS.Pose2D chip = otos.getPosition();
        long now = System.nanoTime();

        headingOffset = pose.heading() - chip.h;
        driftRemovedRad = 0;
        double[] offset = rotate(offsetX, offsetY, pose.heading());
        sensorX = pose.x() + offset[0];
        sensorY = pose.y() + offset[1];

        lastChipX = chip.x;
        lastChipY = chip.y;
        lastChipH = chip.h;
        lastNanos = now;
        anchorX = chip.x;
        anchorY = chip.y;
        anchorNanos = now;
        still = false;
        waiting.clear();

        state = MotionState.ofVelocity(pose, new Velocity(0, 0, 0));
    }

    @Override
    public void update() {
        SparkFunOTOS.Pose2D chip = otos.getPosition();
        SparkFunOTOS.Pose2D chipVel = otos.getVelocity();
        long now = System.nanoTime();
        double dt = (now - lastNanos) / 1e9;
        lastNanos = now;

        double dChipX = chip.x - lastChipX;
        double dChipY = chip.y - lastChipY;
        double dChipH = wrap(chip.h - lastChipH);
        lastChipX = chip.x;
        lastChipY = chip.y;
        lastChipH = chip.h;

        if (driftCorrection) {
            removeDrift(chip, dChipH, dt, now);
        }

        double heading = chip.h - driftRemovedRad + headingOffset;

        // The angle from the chip's x/y to the field's x/y. The chip added up this move using its
        // drifted heading, so the drift removed so far is turned back out.
        double turn = headingOffset + mountAngleRad - driftRemovedRad;
        double cos = Math.cos(turn), sin = Math.sin(turn);

        // Where the OTOS itself has moved this loop, in field directions.
        sensorX += dChipX * cos - dChipY * sin;
        sensorY += dChipX * sin + dChipY * cos;

        // Center = where the OTOS is now, minus its offset pointing the way the robot faces now.
        double[] offsetNow = rotate(offsetX, offsetY, heading);
        double x = sensorX - offsetNow[0];
        double y = sensorY - offsetNow[1];

        // Velocity: the OTOS's, in field directions, minus the extra speed it gets from swinging around the center.
        double omega = chipVel.h - (driftCorrection ? driftRateRadPerSec : 0);
        double vx = chipVel.x * cos - chipVel.y * sin + omega * offsetNow[1];
        double vy = chipVel.x * sin + chipVel.y * cos - omega * offsetNow[0];

        state = MotionState.ofVelocity(new Pose(x, y, heading), new Velocity(vx, vy, omega));
    }

    /**
     * 1. Every loop: subtract the learned drift rate (what happens while moving).
     * 2. Camera still for STILL_SECONDS: this loop's heading change goes in the waiting line.
     * 3. Camera moved, or the heading turned faster than drift can: the robot is moving; whatever
     *    is waiting was real motion and keeps only step 1.
     * 4. Waited GUARD_SECONDS with the camera still in place: the WHOLE change was drift.
     *    Remove the rest of it, and learn the rate from it.
     */
    private void removeDrift(SparkFunOTOS.Pose2D chip, double dChipH, double dt, long now) {
        if (dt <= 0 || dt > MAX_DT_SECONDS) {
            // A pause, not a loop: start the still timer over, learn nothing from it.
            anchorX = chip.x;
            anchorY = chip.y;
            anchorNanos = now;
            waiting.clear();
            still = false;
            return;
        }

        double removedNow = driftRateRadPerSec * dt;
        driftRemovedRad += removedNow;
        totalDriftRemovedRad += removedNow;

        boolean cameraMoved = Math.hypot(chip.x - anchorX, chip.y - anchorY) > STILL_RADIUS_IN;
        boolean turnedForReal = Math.abs(dChipH) > Math.max(MAX_DRIFT_RAD_PER_SEC * dt, MIN_REAL_TURN_RAD);
        if (cameraMoved || turnedForReal) {
            anchorX = chip.x;
            anchorY = chip.y;
            anchorNanos = now;
            waiting.clear();
        } else if ((now - anchorNanos) / 1e9 >= STILL_SECONDS) {
            waiting.addLast(new double[]{now, dChipH, dt, removedNow});
        }

        long guardNanos = (long) (GUARD_SECONDS * 1e9);
        while (!waiting.isEmpty() && waiting.peekFirst()[0] <= now - guardNanos) {
            double[] s = waiting.pollFirst();
            double rest = s[1] - s[3];
            driftRemovedRad += rest;
            totalDriftRemovedRad += rest;
            double k = Math.min(1.0, s[2] / RATE_SETTLE_SECONDS);
            driftRateRadPerSec += k * (s[1] / s[2] - driftRateRadPerSec);
            driftRateRadPerSec = Math.max(-MAX_LEARNED_RATE_RAD_PER_SEC,
                    Math.min(MAX_LEARNED_RATE_RAD_PER_SEC, driftRateRadPerSec));
        }

        still = (now - anchorNanos) / 1e9 >= STILL_SECONDS + GUARD_SECONDS;
    }

    private static double[] rotate(double x, double y, double angle) {
        double c = Math.cos(angle), s = Math.sin(angle);
        return new double[]{x * c - y * s, x * s + y * c};
    }

    /** An angle change, kept between -180 and 180 deg (the chip's heading wraps around). */
    private static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    @Override
    public MotionState state() {
        return state;
    }

    @Override
    public void reset() {
        otos.resetTracking();
        setPose(new Pose(0, 0, 0));
    }

    // ---- For telemetry (Drive Test) ----

    /** True while the camera hasn't moved for STILL_SECONDS (heading changes then count as drift). */
    public boolean isStill() {
        return still;
    }

    /** The learned drift rate, in degrees per second (+ = heading creeps up). */
    public double driftRateDegPerSec() {
        return Math.toDegrees(driftRateRadPerSec);
    }

    /** How much drift has been removed since INIT, in degrees. */
    public double totalDriftRemovedDeg() {
        return Math.toDegrees(totalDriftRemovedRad);
    }

    /** The chip itself, for Drive Test's checks. */
    public SparkFunOTOS chip() {
        return otos;
    }
}
