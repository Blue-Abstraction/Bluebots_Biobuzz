package org.firstinspires.ftc.teamcode.Constants;

/**
 * Every name in the Driver Station robot configuration lives HERE and only here.
 * If a wire moves or a device gets renamed, you change one line instead of hunting
 * through every OpMode.
 */
public final class HardwareNames {
    private HardwareNames() {}

    // Drivetrain
    public static final String FRONT_LEFT  = "FLW";
    public static final String FRONT_RIGHT = "FRW";
    public static final String BACK_LEFT   = "BLW";
    public static final String BACK_RIGHT  = "BRW";

    // Mechanisms
    // Intake: two motors, each spinning a pair of opposite sides
    public static final String INTAKE_FRONT_BACK = "intakeFrontBack";
    public static final String INTAKE_LEFT_RIGHT = "intakeLeftRight";

    public static final String FLYWHEEL = "flywheel";
    public static final String DYE_ROTOR = "dyeRotor";

    public static final String TURRET = "turret";

    public static final String HOOD = "hood";   // not used: the hood is fixed

    public static final String OTOS = "otos";

    /**
     * The turret encoder plugs into the encoder port of a MOTOR port (all 8 motor ports are taken),
     * so this must be the name of the motor on that port, ideally a drive motor such as FRONT_LEFT
     * (the OTOS does the tracking, so drive encoders are free). Not the flywheel: it needs its own.
     * While this name isn't in the configuration, auto-aim is off and the dpad still works.
     */
    public static final String TURRET_ENCODER = "intakeFrontBack";
}
