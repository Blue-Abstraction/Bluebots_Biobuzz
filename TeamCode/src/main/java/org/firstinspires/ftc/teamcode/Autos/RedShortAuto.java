package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Util.Alliance;

/** Shoot the preload, collect from the corner, shoot again, then park. (Skips the 2nd collect.) */
@Autonomous(name = "Red Short Auto", group = "!Competition", preselectTeleOp = "Red TeleOp")
public class RedShortAuto extends MainAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected boolean parkAfterSecondShot() {
        return true;
    }
}
