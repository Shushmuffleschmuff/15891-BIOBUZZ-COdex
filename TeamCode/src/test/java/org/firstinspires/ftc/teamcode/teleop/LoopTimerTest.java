package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class LoopTimerTest {
    @Test public void showsAverageAndWorstOnceASecondHasPassed() {
        LoopTimer timer = new LoopTimer();
        timer.update(100.0);
        timer.update(100.2);
        assertEquals(0.0, timer.averageMs(), 1e-6);
        timer.update(100.8);
        timer.update(101.1);
        assertEquals(1100.0 / 3, timer.averageMs(), 1e-6);
        assertEquals(600.0, timer.worstMs(), 1e-6);
    }

    @Test public void forgetsAnOldSlowLoop() {
        LoopTimer timer = new LoopTimer();
        timer.update(0.0);
        timer.update(1.5);
        assertEquals(1500.0, timer.worstMs(), 1e-6);
        timer.update(2.25);
        timer.update(3.0);
        assertEquals(750.0, timer.worstMs(), 1e-6);
    }
}
