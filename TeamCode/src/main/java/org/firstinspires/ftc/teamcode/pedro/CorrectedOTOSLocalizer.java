package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Constants.HardwareNames;

/**
 * OTOS localizer that does the mount-angle and offset math in OUR code instead of on the chip.
 *
 * Why: our OTOS accepts its scalars, but ignores its offset settings (Drive Test showed the chip's
 * offset staying at 0 whatever we sent). So the chip is told "no offset", and this class:
 *   1. turns the chip's readings by MOUNT_ANGLE, so "forward" on the robot is +x, and
 *   2. moves the result from where the OTOS sits to the robot's CENTER, using OFFSET_X/Y.
 *
 * Everything else (scalars, IMU calibration) is still done by the chip.
 *
 *   mountAngleRad  turns the readings; check: push forward -> x goes UP, y stays ~0
 *   offsetX/Y      where the OTOS is, from the robot's center, in inches:
 *                  x = forward (+) / back (-), y = left (+) / right (-)
 */
public class CorrectedOTOSLocalizer implements Localizer {

    private final SparkFunOTOS otos;
    private final double mountAngleRad;
    private final double offsetX, offsetY;

    // Taken when setPose() is called: where the robot was put, and what the chip read then.
    private Pose startPose = new Pose(0, 0, 0);
    private double chipX0, chipY0, chipH0;

    private MotionState state;

    public CorrectedOTOSLocalizer(HardwareMap hardwareMap, double linearScalar, double angularScalar,
                                  double mountAngleRad, double offsetX, double offsetY) {
        this.mountAngleRad = mountAngleRad;
        this.offsetX = offsetX;
        this.offsetY = offsetY;

        otos = hardwareMap.get(SparkFunOTOS.class, HardwareNames.OTOS);
        otos.setLinearUnit(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH);
        otos.setAngularUnit(AngleUnit.RADIANS);
        otos.setOffset(new SparkFunOTOS.Pose2D(0, 0, 0));   // we do the offset ourselves
        otos.setLinearScalar(linearScalar);
        otos.setAngularScalar(angularScalar);
        otos.calibrateImu();      // robot must be still
        otos.resetTracking();

        setPose(new Pose(0, 0, 0));
    }

    /** "The robot's center is HERE, facing THIS way." Remembers the chip's reading at this moment. */
    @Override
    public void setPose(Pose pose) {
        SparkFunOTOS.Pose2D chip = otos.getPosition();
        chipX0 = chip.x;
        chipY0 = chip.y;
        chipH0 = chip.h;
        startPose = pose;
        state = MotionState.ofVelocity(pose, new Velocity(0, 0, 0));
    }

    @Override
    public void update() {
        SparkFunOTOS.Pose2D chip = otos.getPosition();
        SparkFunOTOS.Pose2D chipVel = otos.getVelocity();

        // Heading: how far the chip has turned since setPose, added to where we started.
        double heading = startPose.heading() + (chip.h - chipH0);

        // The angle between the chip's x/y and the field's x/y (fixed while the robot drives).
        double turn = startPose.heading() - chipH0 + mountAngleRad;
        double cos = Math.cos(turn), sin = Math.sin(turn);

        // Where the OTOS itself has moved, in field directions.
        double dx = chip.x - chipX0, dy = chip.y - chipY0;
        double sensorMovedX = dx * cos - dy * sin;
        double sensorMovedY = dx * sin + dy * cos;

        // The OTOS's offset from the center, pointing the way the robot faces then and now.
        double[] offsetAtStart = rotate(offsetX, offsetY, startPose.heading());
        double[] offsetNow = rotate(offsetX, offsetY, heading);

        // Center = where the OTOS is now, minus its offset now.
        double x = startPose.x() + offsetAtStart[0] + sensorMovedX - offsetNow[0];
        double y = startPose.y() + offsetAtStart[1] + sensorMovedY - offsetNow[1];

        // Velocity: the OTOS's, in field directions, minus the extra speed it gets from swinging around the center.
        double omega = chipVel.h;
        double vx = chipVel.x * cos - chipVel.y * sin + omega * offsetNow[1];
        double vy = chipVel.x * sin + chipVel.y * cos - omega * offsetNow[0];

        state = MotionState.ofVelocity(new Pose(x, y, heading), new Velocity(vx, vy, omega));
    }

    private static double[] rotate(double x, double y, double angle) {
        double c = Math.cos(angle), s = Math.sin(angle);
        return new double[]{x * c - y * s, x * s + y * c};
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

    /** The chip itself, for Drive Test's checks. */
    public SparkFunOTOS chip() {
        return otos;
    }
}