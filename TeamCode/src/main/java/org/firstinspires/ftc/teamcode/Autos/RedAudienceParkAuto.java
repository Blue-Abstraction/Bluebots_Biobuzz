package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Util.Alliance;

// Same start as the main auto; shoots the preload, then one curve to the park box (not under the hives).
// preselectTeleOp: after auto ends, the Driver Station selects Red TeleOp automatically.
@Autonomous(name = "Red Park From Audience Side", group = "!Competition", preselectTeleOp = "Red TeleOp")
public class RedAudienceParkAuto extends MainAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Plan plan() {
        return Plan.AUDIENCE_PARK;
    }
}
