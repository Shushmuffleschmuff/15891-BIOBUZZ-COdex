package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Decides how one flywheel is driven. This is the bang-bang part of the flywheel controller.
 *
 *   OFF         no power, coasting. Switched on: FULL_POWER if far below target, else HOLDING.
 *   FULL_POWER  power 1.0. Nearly at target: HOLDING. No reading: FAULT.
 *   HOLDING     the hub's PIDF holds the target. Speed drops a lot after a shot: FULL_POWER.
 *   FAULT       no power until switched off and on again.
 *
 * Switching off goes back to OFF from any state. Full power starts further from the target than
 * it ends, so the two never swap back and forth.
 */
public final class FlywheelControl {
    public enum State { OFF, FULL_POWER, HOLDING, FAULT }

    /** Full power this long without reaching the target means it cannot get there. */
    static final double GIVE_UP_S = 4.0;
    /** By this long at full power the encoder must show at least MOVING_RPM. */
    static final double MUST_MOVE_S = 1.0;
    static final double MOVING_RPM = 100.0;

    private State state = State.OFF;
    private double fullPowerSinceS;
    /** The target that full power could not reach. NaN if there is none. */
    private double unreachableRpm = Double.NaN;

    public State state() { return state; }

    /**
     * Call once per loop.
     *
     * @param belowRpm full power starts this far below target. 0 or less turns full power off.
     * @param endsRpm  full power ends this far below target.
     */
    public State update(boolean on, double targetRpm, double rpm, double nowS,
                        double belowRpm, double endsRpm) {
        if (!on) {
            state = State.OFF;
            unreachableRpm = Double.NaN;
            return state;
        }
        switch (state) {
            case HOLDING:
                // It got there after all, so full power may be used again.
                if (rpm >= targetRpm - endGap(belowRpm, endsRpm)) unreachableRpm = Double.NaN;
                chooseFullPowerOrHolding(targetRpm, rpm, nowS, belowRpm);
                break;
            case OFF:
                chooseFullPowerOrHolding(targetRpm, rpm, nowS, belowRpm);
                break;
            case FULL_POWER:
                checkFullPower(targetRpm, rpm, nowS, belowRpm, endsRpm);
                break;
            case FAULT:
                break;
        }
        return state;
    }

    private void chooseFullPowerOrHolding(double targetRpm, double rpm, double nowS,
                                          double belowRpm) {
        boolean farBelow = belowRpm > 0 && rpm <= targetRpm - belowRpm;
        if (farBelow && targetRpm != unreachableRpm) {
            state = State.FULL_POWER;
            fullPowerSinceS = nowS;
        } else {
            state = State.HOLDING;
        }
    }

    /** How far below target full power ends. Always less than where it starts. */
    private static double endGap(double belowRpm, double endsRpm) {
        return endsRpm < belowRpm ? Math.max(0.0, endsRpm) : belowRpm / 2.0;
    }

    private void checkFullPower(double targetRpm, double rpm, double nowS,
                                double belowRpm, double endsRpm) {
        double secondsAtFullPower = nowS - fullPowerSinceS;

        if (belowRpm <= 0 || rpm >= targetRpm - endGap(belowRpm, endsRpm)) {
            state = State.HOLDING;
        } else if (secondsAtFullPower >= MUST_MOVE_S && rpm < MOVING_RPM) {
            state = State.FAULT;
        } else if (secondsAtFullPower > GIVE_UP_S) {
            unreachableRpm = targetRpm;
            state = State.HOLDING;
        }
    }
}
