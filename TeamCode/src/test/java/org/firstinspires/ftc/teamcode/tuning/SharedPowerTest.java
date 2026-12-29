package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class SharedPowerTest {
    private static final MotorCommand.Gains GAINS = new MotorCommand.Gains(45, 1.2, 0, 13);
    private final SharedPower shared = new SharedPower();

    @Test public void offAndFullPowerPassStraightThrough() {
        assertEquals(0, shared.powerFor(MotorCommand.OFF, 3000, 0), 0);
        assertEquals(1, shared.powerFor(MotorCommand.FULL_POWER, 3000, 0.01), 0);
    }

    @Test public void holdingStartsFromFAndNewNumbersStartClean() {
        double f = 13 * 1400 / 32767.0; // 3000 RPM is 1400 ticks per second
        MotorCommand first = MotorCommand.holdSpeed(3000, GAINS);
        assertEquals(f, shared.powerFor(first, 3000, 0), 1e-9);
        double power = 0;
        for (int n = 1; n < 50; n++) power = shared.powerFor(first, 2950, n * 0.01);
        assertTrue("I builds up: " + power, power > f + 0.05);
        assertEquals(f, shared.powerFor(MotorCommand.holdSpeed(3000, GAINS), 3000, 0.5), 1e-9);
    }
}
