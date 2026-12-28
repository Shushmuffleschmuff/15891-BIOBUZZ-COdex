package org.firstinspires.ftc.teamcode.aim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class PoseSanityTest {
    private final PoseSanity sanity = new PoseSanity(60.0);

    @Test public void fullSpeedDrivingIsBelieved() {
        for (int i = 0; i <= 100; i++) assertTrue(sanity.check(-60 + i * 1.2, 10, i * 0.02));
        assertEquals("", sanity.fault());
    }

    @Test public void aJumpStaysAFaultUntilReset() {
        assertTrue(sanity.check(0, 0, 0));
        assertFalse(sanity.check(20, 0, 0.02));
        assertEquals("POSE JUMPED", sanity.fault());
        assertFalse(sanity.check(20, 0, 0.04));
        sanity.reset();
        assertTrue(sanity.check(20, 0, 0.06));
    }

    @Test public void offTheFieldIsAFault() {
        assertTrue(sanity.check(76, 0, 0));
        sanity.reset();
        assertFalse(sanity.check(0, -77, 0));
        assertEquals("OFF FIELD", sanity.fault());
    }

    @Test public void drivingBetweenChecksIsNotAJump() {
        assertTrue(sanity.check(0, 0, 0));
        assertTrue(sanity.check(40, 0, 1.0));
    }

    @Test public void notANumberIsRejectedButNotRemembered() {
        assertFalse(sanity.check(Double.NaN, 0, 0));
        assertEquals("", sanity.fault());
        assertTrue(sanity.check(0, 0, 0.02));
    }
}
