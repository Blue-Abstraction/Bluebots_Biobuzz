package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Util.Alliance;

// Same start as the main auto; shoots the preload, then one curve to the park box (not under the hives).
// preselectTeleOp: after auto ends, the Driver Station selects Blue TeleOp automatically.
@Autonomous(name = "Blue Park From Audience Side", group = "!Competition", preselectTeleOp = "Blue TeleOp")
public class BlueAudienceParkAuto extends MainAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Plan plan() {
        return Plan.AUDIENCE_PARK;
    }
}
