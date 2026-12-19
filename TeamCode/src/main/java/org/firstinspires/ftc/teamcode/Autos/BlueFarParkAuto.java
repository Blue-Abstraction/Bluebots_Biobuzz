package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Util.Alliance;

// Short auto: starts at shooting spot #2 by the far wall, shoots the preload at the far hive, parks.
// preselectTeleOp: after auto ends, the Driver Station selects Blue TeleOp automatically.
@Autonomous(name = "Blue Park From Far Side", group = "!Competition", preselectTeleOp = "Blue TeleOp")
public class BlueFarParkAuto extends MainAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Plan plan() {
        return Plan.FAR_PARK;
    }
}
