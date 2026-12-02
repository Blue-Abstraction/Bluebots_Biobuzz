package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.constants.HardwareNames;
import org.firstinspires.ftc.teamcode.constants.HardwareNames;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Spins ONE drive wheel at a time while its button is held.
 *
 * The buttons sit where the wheels are (looking down at the robot, front at the top):
 *
 *            Y = front right
 *   X = front left
 *            B = back right
 *   A = back left
 *
 *   hold X / Y / A / B = spin that wheel (you can hold more than one)
 *   right bumper (hold) = spin backwards instead
 *   dpad up / down      = power +/- 0.1 (starts at 0.3)
 *
 * Directions come from the Mecanum tuner (pedro/Constants.drivetrainConfig), so with the
 * robot up on a box, every wheel's TOP should move toward the robot's front when spun forward.
 *
 * Telemetry also shows each motor's encoder speed and current draw, plus battery voltage,
 * which helps spot a dragging wheel, a missing encoder cable, or a voltage dip.
 */
@TeleOp(name = "Wheel Test", group = "Testing")
public class WheelTest extends OpMode {

    private DcMotorEx frontLeft, frontRight, backLeft, backRight;   // null if not in the configuration
    private double power = 0.3;

    @Override
    public void init() {
        frontLeft  = setUp(HardwareNames.FRONT_LEFT,  Constants.drivetrainConfig.frontLeftDirection.get());
        frontRight = setUp(HardwareNames.FRONT_RIGHT, Constants.drivetrainConfig.frontRightDirection.get());
        backLeft   = setUp(HardwareNames.BACK_LEFT,   Constants.drivetrainConfig.backLeftDirection.get());
        backRight  = setUp(HardwareNames.BACK_RIGHT,  Constants.drivetrainConfig.backRightDirection.get());

        telemetry.addLine("Put the robot on a box so the wheels spin freely.");
        telemetry.update();
    }

    private DcMotorEx setUp(String name, DcMotorSimple.Direction direction) {
        DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
        if (motor != null) {
            motor.setDirection(direction);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // plain power, but the encoder still counts
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        return motor;
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) power = Math.min(1.0, power + 0.1);
        if (gamepad1.dpadDownWasPressed()) power = Math.max(0.1, power - 0.1);
        double p = gamepad1.right_bumper ? -power : power;

        run(frontLeft,  gamepad1.x ? p : 0);
        run(frontRight, gamepad1.y ? p : 0);
        run(backLeft,   gamepad1.a ? p : 0);
        run(backRight,  gamepad1.b ? p : 0);

        telemetry.addData("Power", "%.1f %s", power, gamepad1.right_bumper ? "(BACKWARDS)" : "");
        show("X  front left ", org.firstinspires.ftc.teamcode.constants.HardwareNames.FRONT_LEFT, frontLeft);
        show("Y  front right", HardwareNames.FRONT_RIGHT, frontRight);
        show("A  back left  ", HardwareNames.BACK_LEFT, backLeft);
        show("B  back right ", HardwareNames.BACK_RIGHT, backRight);
        telemetry.addData("Battery", "%.2f V", batteryVoltage());
        telemetry.update();
    }

    private void run(DcMotorEx motor, double p) {
        if (motor != null) motor.setPower(p);
    }

    private void show(String label, String name, DcMotorEx motor) {
        if (motor == null) {
            telemetry.addData(label, "NOT CONNECTED (no \"%s\" in config)", name);
            return;
        }
        telemetry.addData(label, "%s  %6.0f ticks/s  %.2f A",
                name, motor.getVelocity(), motor.getCurrent(CurrentUnit.AMPS));
    }

    /** Lowest reading across the hubs (each hub has its own voltage sensor). */
    private double batteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0) lowest = Math.min(lowest, v);
        }
        return lowest == Double.POSITIVE_INFINITY ? 0 : lowest;
    }

    @Override
    public void stop() {
        run(frontLeft, 0);
        run(frontRight, 0);
        run(backLeft, 0);
        run(backRight, 0);
    }
}