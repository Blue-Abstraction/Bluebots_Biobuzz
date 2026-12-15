package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Util.Alliance;

/** Leaves the start and parks. No intake or shooting. See DriveOnlyAuto. */
@Autonomous(name = "Red Drive Only Auto", group = "!Competition", preselectTeleOp = "Red TeleOp")
public class RedDriveOnlyAuto extends DriveOnlyAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
