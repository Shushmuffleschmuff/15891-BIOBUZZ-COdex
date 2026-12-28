package org.firstinspires.ftc.teamcode.aim;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.config.Config;
import org.junit.Test;

public class ResetCornerTest {
    @Test public void redIsItsDriversRightCornerFacingTheField() {
        double back = Config.Field.WALL_IN - Config.Field.ROBOT_CENTRE_TO_BACK_IN;
        double side = Config.Field.WALL_IN - Config.Field.ROBOT_WIDTH_IN / 2.0;
        // RED drivers stand at -X looking toward +X, so their right is -Y.
        assertEquals(-back, ResetCorner.x(Alliance.RED), 1e-9);
        assertEquals(-side, ResetCorner.y(Alliance.RED), 1e-9);
        assertEquals(0.0, ResetCorner.headingRad(Alliance.RED), 1e-9);
    }

    @Test public void blueIsRedTurnedHalfWayRound() {
        assertEquals(-ResetCorner.x(Alliance.RED), ResetCorner.x(Alliance.BLUE), 1e-9);
        assertEquals(-ResetCorner.y(Alliance.RED), ResetCorner.y(Alliance.BLUE), 1e-9);
        assertEquals(Math.PI, ResetCorner.headingRad(Alliance.BLUE), 1e-9);
    }

    @Test public void bothAlliancesAimTheSameWayFromTheirCorner() {
        assertEquals(cornerAim(Alliance.RED), cornerAim(Alliance.BLUE), 1e-9);
    }

    private static double cornerAim(Alliance a) {
        double y = ResetCorner.y(a);
        double[] t = FieldTargets.cellAimPoint(a, FieldTargets.cellForHalf(y, FieldTargets.Cell.NORTH));
        return AimMath.angleToTargetDeg(ResetCorner.x(a), y, ResetCorner.headingRad(a), t[0], t[1]);
    }
}
