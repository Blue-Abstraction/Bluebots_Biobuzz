package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Util.Alliance;

/** Leaves the start and parks. No intake or shooting. See DriveOnlyAuto. */
@Autonomous(name = "Blue Drive Only Auto", group = "!Competition", preselectTeleOp = "Blue TeleOp")
public class BlueDriveOnlyAuto extends DriveOnlyAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }
}
