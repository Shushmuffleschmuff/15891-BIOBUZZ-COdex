package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.ResetCorner;
import org.junit.Test;

/**
 * Starting numbers carried over from the last version that worked, so a typo is noticed.
 * Changed one on purpose after tuning? Change it here too.
 */
public class ConfigNumbersTest {
    @Test public void flowerBarHoodAndIntake() {
        assertEquals(0.75, Config.Servos.FLOWER_LEFT_UP, 0);
        assertEquals(0.34, Config.Servos.FLOWER_RIGHT_UP, 0);
        assertEquals(0.0, Config.Servos.FLOWER_LEFT_DOWN, 0);
        assertEquals(0.76, Config.Servos.FLOWER_RIGHT_DOWN, 0);
        assertEquals(0.40, Config.Servos.HOOD, 0);
        assertEquals(0.9, Config.Feed.INTAKE_POWER, 0);
    }

    @Test public void resetCornersAre33950sMovedToTheRight() {
        assertEquals(-62.87, ResetCorner.x(Alliance.RED), 0.01);
        assertEquals(-61.75, ResetCorner.y(Alliance.RED), 0.01);
        assertEquals(62.87, ResetCorner.x(Alliance.BLUE), 0.01);
        assertEquals(61.75, ResetCorner.y(Alliance.BLUE), 0.01);
    }
}
