package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Util.Alliance;

// Short auto: starts at shooting spot #2 by the far wall, shoots the preload at the far hive, parks.
// preselectTeleOp: after auto ends, the Driver Station selects Red TeleOp automatically.
@Autonomous(name = "Red Park From Far Side", group = "!Competition", preselectTeleOp = "Red TeleOp")
public class RedFarParkAuto extends MainAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Plan plan() {
        return Plan.FAR_PARK;
    }
}
