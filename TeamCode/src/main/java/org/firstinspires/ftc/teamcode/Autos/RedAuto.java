package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Util.Alliance;

// preselectTeleOp: after auto ends, the Driver Station selects Red TeleOp automatically.
@Disabled
@Autonomous(name = "Red Auto", group = "!Competition", preselectTeleOp = "Red TeleOp")
public class RedAuto extends MainAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
