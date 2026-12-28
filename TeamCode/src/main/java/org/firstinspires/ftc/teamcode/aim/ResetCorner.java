package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.teamcode.config.Config;

/**
 * The pose used by the driver's reset: the RIGHT corner as seen by the alliance's own drivers, back
 * against their wall, right side against the side wall, facing the field.
 * BLUE is RED turned 180 degrees about the field centre.
 */
public final class ResetCorner {
    private ResetCorner() { }

    public static double x(Alliance alliance) {
        double x = Config.Field.WALL_IN - Config.Field.ROBOT_CENTRE_TO_BACK_IN;
        return alliance == Alliance.RED ? -x : x;
    }

    public static double y(Alliance alliance) {
        double y = Config.Field.WALL_IN - Config.Field.ROBOT_WIDTH_IN / 2.0;
        return alliance == Alliance.RED ? -y : y;
    }

    public static double headingRad(Alliance alliance) {
        return alliance == Alliance.RED ? 0.0 : Math.PI;
    }
}
