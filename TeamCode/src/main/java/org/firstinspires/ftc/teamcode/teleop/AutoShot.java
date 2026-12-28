package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.Config;

/**
 * One automatic shot from one button press. It holds the shoot trigger for the driver, and
 * ShootSequence does the rest: flywheels, gate, feed.
 *
 *   IDLE      nothing. Button pressed: WAITING.
 *   WAITING   trigger held, not feeding yet (wheels spinning up, gate opening). Feeding: FEEDING.
 *   FEEDING   feeds for Config.Feed.AUTO_SHOT_S, then IDLE, which closes the gate.
 *
 * Pressing the button again, or a cancel, goes back to IDLE from any state.
 */
public final class AutoShot {
    public enum State { IDLE, WAITING, FEEDING }

    /** Ends the shot whatever happens, for example if a bad number is typed into Panels. */
    static final double GIVE_UP_S = 10.0;

    private State state = State.IDLE;
    private double startedAtS;
    private double feedingSinceS;

    public State state() { return state; }

    /** Call once per loop. True while the shoot trigger should count as held. */
    public boolean update(boolean pressed, boolean cancel, boolean feeding, double nowS) {
        if (cancel || (state != State.IDLE && (pressed || nowS - startedAtS > GIVE_UP_S))) {
            state = State.IDLE;
            return false;
        }
        switch (state) {
            case IDLE:
                if (pressed) {
                    state = State.WAITING;
                    startedAtS = nowS;
                }
                break;
            case WAITING:
                if (feeding) {
                    state = State.FEEDING;
                    feedingSinceS = nowS;
                }
                break;
            case FEEDING:
                if (nowS - feedingSinceS >= Config.Feed.AUTO_SHOT_S) state = State.IDLE;
                break;
        }
        return state != State.IDLE;
    }
}
