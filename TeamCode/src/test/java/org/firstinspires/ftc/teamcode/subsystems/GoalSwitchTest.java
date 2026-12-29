package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.FieldTargets.Cell;
import org.junit.Test;

/** Drives across the middle of the field and checks which goal the turret is sent to. */
public class GoalSwitchTest {
    private final Turret turret = new Turret((com.qualcomm.robotcore.hardware.DcMotorEx) null);
    private Cell cell = Cell.SOUTH;

    private double aimFrom(Alliance alliance, double x, double y, double headingRad) {
        cell = FieldTargets.cellForHalf(y, cell);
        double[] goal = FieldTargets.cellAimPoint(alliance, cell);
        turret.aimAt(x, y, headingRad, 0, 0, 0, goal[0], goal[1]);
        return turret.targetDeg();
    }

    @Test public void redSwitchesGoalsBothWays() {
        // 30 in left of the goals, facing +X. The goals are 9.264 in either side of the middle.
        double x = -FieldTargets.HIVE_X_IN - 30;
        assertEquals(Math.toDegrees(Math.atan2(-9.264 + 3, 30)), aimFrom(Alliance.RED, x, -3, 0), 0.01);
        assertEquals(Math.toDegrees(Math.atan2(-9.264 - 1, 30)), aimFrom(Alliance.RED, x, 1, 0), 0.01);
        assertEquals(Math.toDegrees(Math.atan2(9.264 - 3, 30)), aimFrom(Alliance.RED, x, 3, 0), 0.01);
        assertEquals(Math.toDegrees(Math.atan2(9.264 + 1, 30)), aimFrom(Alliance.RED, x, -1, 0), 0.01);
        assertEquals(Math.toDegrees(Math.atan2(-9.264 + 3, 30)), aimFrom(Alliance.RED, x, -3, 0), 0.01);
    }

    @Test public void blueSwitchesGoalsBothWays() {
        // The same drive turned 180 degrees: BLUE starts on the north half, facing -X.
        double x = FieldTargets.HIVE_X_IN + 30;
        assertEquals(Math.toDegrees(Math.atan2(-9.264 + 3, 30)), aimFrom(Alliance.BLUE, x, 3, Math.PI), 0.01);
        assertEquals(Math.toDegrees(Math.atan2(9.264 - 3, 30)), aimFrom(Alliance.BLUE, x, -3, Math.PI), 0.01);
        assertEquals(Math.toDegrees(Math.atan2(-9.264 + 3, 30)), aimFrom(Alliance.BLUE, x, 3, Math.PI), 0.01);
    }
}
