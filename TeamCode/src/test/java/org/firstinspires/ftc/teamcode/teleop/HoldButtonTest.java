package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class HoldButtonTest {
    private final HoldButton button = new HoldButton(0.5);

    @Test public void firesOncePerHold() {
        assertFalse(button.update(true, 10.0));
        assertFalse(button.update(true, 10.25));
        assertTrue(button.update(true, 10.5));
        assertFalse(button.update(true, 20.0));
    }

    @Test public void releaseStartsTheHoldAgain() {
        button.update(true, 0.0);
        button.update(false, 0.25);
        assertFalse(button.update(true, 0.5));
        assertFalse(button.update(true, 0.75));
        assertTrue(button.update(true, 1.0));
        button.update(false, 1.25);
        button.update(true, 2.0);
        assertTrue(button.update(true, 2.5));
    }
}
