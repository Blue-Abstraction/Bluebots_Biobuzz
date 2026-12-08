package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants.HardwareNames;
import org.firstinspires.ftc.teamcode.Constants.TurretConstants;
import org.firstinspires.ftc.teamcode.Util.AngleUtil;
import org.firstinspires.ftc.teamcode.Util.CachedCRServo;

/**
 * Turret on a CR servo, angle read from an external encoder.
 * Angle convention: 0 = straight forward, + = left (CCW), same as Pedro heading.
 * The turret can spin forever, so it always takes the short way around.
 */
public class Turret implements Subsystem {

    public enum State { SPIN_CW, SPIN_CCW, AIM, OFF }
    private State state = State.OFF;
    private double power = 0;

    private final CachedCRServo servo;
    private final DcMotorEx encoder;     // the motor port the encoder is plugged into
    private int zeroTicks = 0;

    // Set every loop by the TeleOp while aiming.
    private double aimTargetRad = 0;
    private double robotOmega = 0;       // robot angular velocity, rad/s

    public Turret(HardwareMap hw) {
        CRServo raw = hw.tryGet(CRServo.class, HardwareNames.TURRET);
        if (raw != null) {
            servo = new CachedCRServo(raw, .01);
            servo.setReversed(TurretConstants.REVERSED);
        } else {
            servo = null;
        }

        encoder = hw.tryGet(DcMotorEx.class, HardwareNames.TURRET_ENCODER);
        zero();   // assumes the turret is pointing straight forward at init
    }

    // ============================================================ commands

    public void setState(State state) {
        this.state = state;
    }

    public State getState() {
        return state;
    }

    /** Call every loop while aiming. targetRad is relative to the robot's front. */
    public void setAimTarget(double targetRad, double robotAngularVelocity) {
        aimTargetRad = targetRad;
        robotOmega = robotAngularVelocity;
    }

    /** Call when the turret is pointing straight forward. Saves an offset instead of resetting
     *  the encoder, because the motor on that port may be using it. */
    public void zero() {
        if (encoder != null) zeroTicks = encoder.getCurrentPosition();
    }

    /**
     * Tells the turret its current angle (rad, 0 = forward, + = left) without moving it.
     * Used at teleop init to carry over where auto left the turret.
     */
    public void setAngleRad(double currentAngleRad) {
        if (encoder == null) return;
        double ticksFromForward = currentAngleRad / (2 * Math.PI)
                * TurretConstants.ENCODER_TICKS_PER_REV
                * TurretConstants.ENCODER_REVS_PER_TURRET_REV;
        if (TurretConstants.ENCODER_REVERSED) ticksFromForward = -ticksFromForward;
        zeroTicks = encoder.getCurrentPosition() - (int) Math.round(ticksFromForward);
    }

    // ============================================================ sensing

    /** Turret angle relative to the robot's front, in radians. 0 = forward, + = left (CCW). */
    public double getAngleRad() {
        if (encoder == null) return 0;
        double ticks = encoder.getCurrentPosition() - zeroTicks;
        if (TurretConstants.ENCODER_REVERSED) ticks = -ticks;
        double turretRevs = ticks / (TurretConstants.ENCODER_TICKS_PER_REV
                * TurretConstants.ENCODER_REVS_PER_TURRET_REV);
        return AngleUtil.wrap(turretRevs * 2 * Math.PI);
    }

    /** How far the turret is from the aim target (rad, short way around). */
    public double getAimErrorRad() {
        return AngleUtil.wrap(aimTargetRad - getAngleRad());
    }

    public boolean hasEncoder() {
        return encoder != null;
    }

    // ============================================================ loop

    @Override
    public void periodic() {
        if (servo == null) return;

        switch (state) {
            case SPIN_CW:
                power = TurretConstants.SPIN_POWER;
                break;
            case SPIN_CCW:
                power = -TurretConstants.SPIN_POWER;
                break;
            case AIM:
                power = aimPower();
                break;
            case OFF:
            default:
                power = 0;
                break;
        }

        servo.setPower(power);
    }

    /** P control toward the target, plus feedforward to cancel the robot's own rotation. */
    private double aimPower() {
        if (!hasEncoder()) return 0;   // no sensor = no aiming

        double error = getAimErrorRad();
        double out = 0;
        if (Math.abs(error) > TurretConstants.AIM_TOLERANCE_RAD) {
            out = TurretConstants.AIM_KP * error;
            out += Math.signum(error) * TurretConstants.AIM_MIN_POWER;
        }
        // If the robot spins CCW, the turret must spin CW relative to it to stay on target.
        out += -TurretConstants.AIM_KF * robotOmega;

        out = Math.max(-TurretConstants.AIM_MAX_POWER, Math.min(TurretConstants.AIM_MAX_POWER, out));
        return TurretConstants.AIM_POWER_SIGN * out;
    }

    @Override
    public void stop() {
        power = 0;
        setState(State.OFF);
        if (servo != null) {
            servo.setPower(0);
        }
    }

    public double getPower() {
        return power;
    }

    // ============================================================ telemetry

    @Override
    public void addTelemetry(Telemetry t) {
        if (!isConnected()) {
            t.addData("Turret", "NOT CONNECTED");
            return;
        }
        t.addData("Turret", "%s power %.2f", state, power);
        t.addData("Turret angle", hasEncoder()
                ? String.format("%.1f°", Math.toDegrees(getAngleRad()))
                : "NO ENCODER");
    }

    @Override
    public boolean isConnected() {
        return servo != null;
    }
}