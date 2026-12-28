package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.Config;

/**
 * What to run while the shoot trigger is held.
 *
 *   IDLE         everything off. Trigger pressed: SPINNING_UP.
 *   SPINNING_UP  flywheels on, gate opening. Gate has had time to open, and the flywheels are up
 *                to speed or have been waited for too long: FEEDING.
 *   FEEDING      also feeds pollen, even if the flywheels slow down a little on each shot.
 *
 * Letting go of the trigger goes back to IDLE from any state.
 */
public final class ShootSequence {
    public enum State { IDLE, SPINNING_UP, FEEDING }

    public static final class Output {
        private static final Output IDLE = new Output(false, false, false);
        private static final Output SPINNING_UP = new Output(true, true, false);
        private static final Output FEEDING = new Output(true, true, true);

        public final boolean flywheel;
        public final boolean gateOpen;
        public final boolean feed;

        private Output(boolean flywheel, boolean gateOpen, boolean feed) {
            this.flywheel = flywheel;
            this.gateOpen = gateOpen;
            this.feed = feed;
        }
    }

    private State state = State.IDLE;
    private double pressedAtS;

    public State state() { return state; }

    public Output update(boolean shootHeld, boolean atSpeed, double nowS) {
        if (!shootHeld) {
            state = State.IDLE;
            return Output.IDLE;
        }
        switch (state) {
            case IDLE:
                startSpinningUp(nowS);
                return spinUp(atSpeed, nowS);
            case SPINNING_UP:
                return spinUp(atSpeed, nowS);
            default: // FEEDING
                return Output.FEEDING;
        }
    }

    private void startSpinningUp(double nowS) {
        state = State.SPINNING_UP;
        pressedAtS = nowS;
    }

    private Output spinUp(boolean atSpeed, double nowS) {
        double waitedS = nowS - pressedAtS;
        boolean gateIsOpen = waitedS >= Config.Feed.GATE_OPEN_S;
        boolean flywheelsDone = atSpeed || waitedS >= Config.Feed.MAX_SPINUP_WAIT_S;
        if (!gateIsOpen || !flywheelsDone) return Output.SPINNING_UP;
        state = State.FEEDING;
        return Output.FEEDING;
    }
}
