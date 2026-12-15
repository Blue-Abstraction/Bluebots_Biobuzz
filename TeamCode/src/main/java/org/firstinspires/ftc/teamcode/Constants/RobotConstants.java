package org.firstinspires.ftc.teamcode.Constants;

import org.firstinspires.ftc.teamcode.Util.Alliance;

/**
 * Robot-wide numbers. Units go in the variable name or a comment, always.
 *
 * Constants classes marked @Configurable can be changed live from Panels while the robot runs
 * (fields must be "public static" and NOT final). Live changes reset when the app restarts,
 * so copy good values back into the code.
 */
public class RobotConstants {
    /** Nominal battery voltage that feedforward gains were tuned at. */
    public static double NOMINAL_VOLTAGE = 12.0;

    /** Reading the battery voltage is slow, so refresh it only this often. (23511 does this.) */
    public static double VOLTAGE_REFRESH_SECONDS = 0.2;

    /** Field is 141.5 in square (measured wall to wall; NOT 144). Every field-size calculation uses this. */
    public static double FIELD_WIDTH_IN = 141.5;

    /** How the two alliances' halves of the field relate (see Util/Alliance). BIOBUZZ: ROTATE. */
    public static Alliance.Symmetry FIELD_SYMMETRY = Alliance.Symmetry.ROTATE;

    /**
     * Robot size, in inches, measured to the outside of the frame/bumpers.
     * LENGTH = front to back, WIDTH = side to side.
     * PLACEHOLDERS (18 in is the starting-size limit): MEASURE THE REAL ROBOT.
     * Auto positions against walls and relocalize use half of these, so get them right.
     */
    public static double ROBOT_LENGTH_IN = 18.0;
    public static double ROBOT_WIDTH_IN = 18.0;

    /** Turn the long telemetry list off at competition if loop times get slow. */
    public static boolean VERBOSE_TELEMETRY = true;
}
