package org.firstinspires.ftc.teamcode.aim;

/**
 * Decides what the turret aims with.
 *
 *   PINPOINT  normal: aim from the field position.
 *   BACKUP    the Pinpoint was lost: aim from the hub IMU's heading only. Stays here even if the
 *             Pinpoint comes back, because after losing power its position is wrong.
 */
public final class AimSource {
    public enum State { PINPOINT, BACKUP }

    /** A loose cable may miss a few readings. Longer than this counts as lost. */
    static final double LOST_AFTER_S = 0.25;

    private State state = State.PINPOINT;
    private double lastGoodS = Double.NaN;

    public State state() { return state; }

    /** Call once per loop. poseGood = there is a believable Pinpoint position this loop. */
    public State update(boolean poseGood, double nowS) {
        if (poseGood || Double.isNaN(lastGoodS)) lastGoodS = nowS;
        if (nowS - lastGoodS > LOST_AFTER_S) state = State.BACKUP;
        return state;
    }

    /** The Pinpoint was just given a correct position. */
    public void usePinpoint() {
        state = State.PINPOINT;
        lastGoodS = Double.NaN;
    }

    public void useBackup() { state = State.BACKUP; }
}
