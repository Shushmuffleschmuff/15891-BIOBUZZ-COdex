package org.firstinspires.ftc.teamcode.aim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class AimMathTest {
    private static final double EPS = 1e-6;

    private static double aim(double x, double y, double headingDeg, Alliance a, FieldTargets.Cell c) {
        double[] t = FieldTargets.cellAimPoint(a, c);
        return AimMath.angleToTargetDeg(x, y, Math.toRadians(headingDeg), t[0], t[1]);
    }

    @Test public void cellsAreWhereTheFieldDrawingSays() {
        double[] red = FieldTargets.cellAimPoint(Alliance.RED, FieldTargets.Cell.SOUTH);
        double[] blue = FieldTargets.cellAimPoint(Alliance.BLUE, FieldTargets.Cell.NORTH);
        assertEquals(-12.75, red[0], EPS);
        assertEquals(-9.264, red[1], EPS);
        assertEquals(12.75, blue[0], EPS);
        assertEquals(9.264, blue[1], EPS);
    }

    @Test public void distanceToTheGoal() {
        // 30 across and 40 down from the goal is a 3-4-5 triangle.
        assertEquals(50, FieldTargets.distanceIn(-42.75, -49.264, Alliance.RED, FieldTargets.Cell.SOUTH), EPS);
        assertEquals(50, FieldTargets.distanceIn(42.75, 49.264, Alliance.BLUE, FieldTargets.Cell.NORTH), EPS);
        assertEquals(0, FieldTargets.distanceIn(12.75, -9.264, Alliance.BLUE, FieldTargets.Cell.SOUTH), EPS);
    }

    @Test public void cellFollowsTheRobotsHalfWithoutFlicker() {
        assertEquals(FieldTargets.Cell.NORTH, FieldTargets.cellForHalf(2.1, FieldTargets.Cell.SOUTH));
        assertEquals(FieldTargets.Cell.SOUTH, FieldTargets.cellForHalf(-2.1, FieldTargets.Cell.NORTH));
        assertEquals(FieldTargets.Cell.SOUTH, FieldTargets.cellForHalf(1.9, FieldTargets.Cell.SOUTH));
        assertEquals(FieldTargets.Cell.NORTH, FieldTargets.cellForHalf(-1.9, FieldTargets.Cell.NORTH));
        assertEquals(FieldTargets.Cell.NORTH, FieldTargets.cellForHalf(Double.NaN, FieldTargets.Cell.NORTH));
    }

    @Test public void knownAnglesForBothAlliances() {
        // RED south cell (-12.75, -9.264). 20 left and 20 below it: 45 degrees up to the right.
        assertEquals(45.0, aim(-32.75, -29.264, 0, Alliance.RED, FieldTargets.Cell.SOUTH), EPS);
        // The mirrored BLUE robot faces the other way and sees the same thing.
        assertEquals(45.0, aim(32.75, 29.264, 180, Alliance.BLUE, FieldTargets.Cell.NORTH), EPS);
        // Straight below BLUE's south cell, facing +X: a quarter turn left.
        assertEquals(90.0, aim(12.75, -40, 0, Alliance.BLUE, FieldTargets.Cell.SOUTH), EPS);
        // RED reset corner: 50.124 across, 52.49 up. atan(52.49 / 50.124) = 46.32 degrees.
        assertEquals(46.32, aim(-62.874, -61.754, 0, Alliance.RED, FieldTargets.Cell.SOUTH), 0.01);
    }

    @Test public void turningTheRobotTurnsTheAimTheOtherWay() {
        assertEquals(15.0, aim(-32.75, -29.264, 30, Alliance.RED, FieldTargets.Cell.SOUTH), EPS);
        assertEquals(-45.0, aim(-32.75, -29.264, 90, Alliance.RED, FieldTargets.Cell.SOUTH), EPS);
        assertEquals(135.0, aim(-32.75, -29.264, -90, Alliance.RED, FieldTargets.Cell.SOUTH), EPS);
        assertEquals(45.0, aim(-32.75, -29.264, 720, Alliance.RED, FieldTargets.Cell.SOUTH), EPS);
    }

    @Test public void wrap() {
        assertEquals(180.0, AimMath.wrapDeg(180), EPS);
        assertEquals(180.0, AimMath.wrapDeg(-180), EPS);
        assertEquals(-170.0, AimMath.wrapDeg(190), EPS);
        assertEquals(10.0, AimMath.wrapDeg(-710), EPS);
        assertTrue(Math.abs(AimMath.wrapDeg(1e300)) <= 180.0);
        assertTrue(Double.isNaN(AimMath.wrapDeg(Double.POSITIVE_INFINITY)));
    }

    @Test public void choosesTheNearestAngleInsideTheLimits() {
        assertEquals(190, AimMath.chooseTurretAngle(-170, 170, -270, 270), EPS); // short way
        assertEquals(-170, AimMath.chooseTurretAngle(-170, -100, -270, 270), EPS);
        assertEquals(-170, AimMath.chooseTurretAngle(-170, 170, -180, 180), EPS); // 190 is too far
        assertEquals(90, AimMath.chooseTurretAngle(120, 0, -90, 90), EPS);       // out of reach
        assertEquals(-90, AimMath.chooseTurretAngle(-120, 80, -90, 90), EPS);
        assertEquals(20, AimMath.chooseTurretAngle(20, 0, 90, -90), EPS);        // limits swapped
    }

    @Test public void targetRate() {
        // Target 10 in ahead (+X), robot moving +Y at 10 in/s: the target falls behind to the right.
        assertEquals(-Math.toDegrees(1), AimMath.targetRateDegPerS(0, 0, 0, 10, 0, 10, 0), EPS);
        // Turning left at 1 rad/s makes the target move right on the turret.
        assertEquals(-Math.toDegrees(1), AimMath.targetRateDegPerS(0, 0, 0, 0, 1, 10, 0), EPS);
        assertEquals(0, AimMath.targetRateDegPerS(0, 0, 5, 0, 0, 10, 0), EPS); // straight at it
        assertEquals(0, AimMath.targetRateDegPerS(0, 0, 5, 5, 0, 0, 0), EPS);  // on top of it
    }

    @Test public void targetRateMatchesTheAngleActuallyChanging() {
        double dt = 1e-5;
        double before = AimMath.angleToTargetDeg(-40, -30, 0.4, -12.75, -9.264);
        double after = AimMath.angleToTargetDeg(-40 + 20 * dt, -30 - 35 * dt, 0.4 + 2 * dt, -12.75, -9.264);
        double rate = AimMath.targetRateDegPerS(-40, -30, 20, -35, 2, -12.75, -9.264);
        assertEquals((after - before) / dt, rate, 0.01);
    }
}
