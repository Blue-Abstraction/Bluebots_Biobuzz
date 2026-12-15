package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * The tuners for THIS robot (X-drive as Mecanum + OTOS), in the order to run them.
 * Paste each tuner's printed block into pedro/Constants.java before running the next one.
 */
public class Tuning {

    // 1. Motor directions. https://pedropathing.com/docs/pathing/tuning/drivetrain/mecanum
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    // 2. OTOS: NOT a Pedro tuner on this robot. Use the "OTOS Calibration" OpMode (Testing group),
    //    then put its numbers in pedro/Constants.

    // 3. Path-following gains. Needs steps 1 and 2 pasted into Constants first.
    //    Plain Mecanum on purpose: the tuner measures the robot at raw full power, without the soft start.
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                Constants::createLocalizer,   // our corrected OTOS, not Pedro's plain one
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

    // 4. Driving / Localization / Hold / Line / Curve tests. Needs step 3 pasted first.
    //    Same drivetrain as the autos (with the soft start), so the tests show how the autos will drive.
    @Tuner
    public static Procedure tests() {
        return new Tests(
                Constants::createDrivetrain,
                Constants::createLocalizer,
                () -> new Foresight(Constants.foresightConfig));
    }
}