package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.Arrays;

/**
 * Pedro's Mecanum drivetrain with a SOFT START: a wheel's power can only GROW by
 * rampPerSec each second (5 = from stopped to full power in 0.2 s).
 *
 * Why: jumping from 0 to full power in one loop rocks the robot. The OTOS sits near a corner,
 * so the rocking lifts it off its 10 mm height for a moment and x/y come out wrong.
 *
 * Only increases are limited. Lowering power, braking and stopping happen at once, so Pedro's
 * braking math (it predicts where the robot will stop) is unchanged.
 * When a wheel has to grow faster than allowed, ALL the drive powers are scaled down together,
 * so the robot still moves in the direction Pedro asked for, just more gently.
 *
 * Used for paths, holding and TeleOp (everything built by Constants.create()), and the Tests.
 * NOT used by Pedro's Foresight tuner, which measures the robot at raw full power.
 */
public class SoftStartMecanum extends Mecanum {

    /** A long gap between loops must not allow a big jump all at once. */
    private static final double MAX_STEP_SECONDS = 0.05;

    private final double rampPerSec;
    private long lastNanos = 0;   // 0 = just started or stopped: start from zero power

    public SoftStartMecanum(HardwareMap map, MecanumConfig config, double rampPerSec) {
        super(map, config);
        this.rampPerSec = rampPerSec;
    }

    @Override
    public void applyDrive(DrivePowers powers) {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : Math.min((now - lastNanos) / 1e9, MAX_STEP_SECONDS);
        lastNanos = now;

        if (rampPerSec > 0) {
            // The wheel powers Mecanum would send (scaled so none is above 1), and how much each may grow.
            double[] want = computeWheelPowersUnnormalized(powers);
            double maxAbs = 1.0;
            for (double w : want) maxAbs = Math.max(maxAbs, Math.abs(w));

            double step = rampPerSec * dt;
            double scale = 1.0;
            for (int i = 0; i < want.length; i++) {
                double target = want[i] / maxAbs;
                double before = wheelPowers[i];   // what this wheel got last loop
                // Same direction: may grow from where it is. Reversing: starts again from zero.
                double allowed = (Math.signum(target) == Math.signum(before) ? Math.abs(before) : 0) + step;
                if (Math.abs(target) > allowed) {
                    scale = Math.min(scale, allowed / Math.abs(target));
                }
            }

            if (scale < 1.0) {
                double k = scale / maxAbs;
                powers = new DrivePowers(powers.forward() * k, powers.strafe() * k, powers.turn() * k);
            }
        }

        super.applyDrive(powers);
    }

    @Override
    public void stop(boolean brake) {
        super.stop(brake);
        Arrays.fill(wheelPowers, 0);   // stopped: the next drive starts softly again
        lastNanos = 0;
    }
}