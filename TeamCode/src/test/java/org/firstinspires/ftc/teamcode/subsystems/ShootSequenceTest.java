package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystems.ShootSequence.State;
import org.junit.After;
import org.junit.Test;

public class ShootSequenceTest {
    private static final double WAIT = Config.Feed.MAX_SPINUP_WAIT_S;
    private static final double GATE = Config.Feed.GATE_OPEN_S;
    private final ShootSequence sequence = new ShootSequence();

    private void check(State state, boolean held, boolean atSpeed, double nowS) {
        ShootSequence.Output out = sequence.update(held, atSpeed, nowS);
        assertEquals(state, sequence.state());
        assertEquals(state != State.IDLE, out.flywheel);
        assertEquals(state != State.IDLE, out.gateOpen);
        assertEquals(state == State.FEEDING, out.feed);
    }

    @After public void restoreConfig() { Config.Feed.MAX_SPINUP_WAIT_S = WAIT; }

    private void startFeeding() {
        check(State.SPINNING_UP, true, true, 100);
        check(State.FEEDING, true, true, 101);
    }

    @Test public void idleUntilPressed() {
        assertEquals(State.IDLE, sequence.state());
        check(State.IDLE, false, true, 100);
    }

    @Test public void feedWaitsForSpeed() {
        check(State.SPINNING_UP, true, false, 100);
        check(State.SPINNING_UP, true, false, 100 + WAIT * 0.9);
        check(State.FEEDING, true, true, 100 + WAIT * 0.95);
    }

    @Test public void waitsForTheGateEvenIfAlreadyAtSpeed() {
        check(State.SPINNING_UP, true, true, 100);
        check(State.SPINNING_UP, true, true, 100 + GATE - 0.01);
        check(State.FEEDING, true, true, 100 + GATE + 0.01);
    }

    @Test public void waitsForTheGateEvenIfTheSpinUpWaitIsShorter() {
        Config.Feed.MAX_SPINUP_WAIT_S = 0.0;
        check(State.SPINNING_UP, true, false, 100);
        check(State.SPINNING_UP, true, false, 100 + GATE - 0.01);
        check(State.FEEDING, true, false, 100 + GATE + 0.01);
    }

    @Test public void feedStartsAfterTimeout() {
        sequence.update(true, false, 100);
        assertFalse(sequence.update(true, false, 100 + WAIT - 0.01).feed);
        assertTrue(sequence.update(true, false, 100 + WAIT + 0.01).feed);
    }

    @Test public void rpmDipDoesNotStopFeed() {
        startFeeding();
        check(State.FEEDING, true, false, 101.1);
    }

    @Test public void releaseStopsAndNextPressStartsOver() {
        startFeeding();
        check(State.IDLE, false, true, 102);
        check(State.SPINNING_UP, true, false, 200);
        check(State.SPINNING_UP, true, false, 200 + WAIT * 0.9);
        check(State.IDLE, false, false, 200 + WAIT * 0.95);
        check(State.SPINNING_UP, true, false, 300);
    }
}
