package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Util.Alliance;

/** Shoot the preload, collect from the corner, shoot again, then park. (Skips the 2nd collect.) */
@Autonomous(name = "Blue Short Auto", group = "!Competition", preselectTeleOp = "Blue TeleOp")
public class BlueShortAuto extends MainAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected boolean parkAfterSecondShot() {
        return true;
    }
}
