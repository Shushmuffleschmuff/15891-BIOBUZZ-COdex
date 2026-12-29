package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Controls the flywheel startup and operating states.
 *
 * OFF        Motors stopped.
 * FULL_POWER Accelerates both motors at full power.
 * HOLDING    FlywheelPidf controls both motors.
 * FAULT      Stops both motors after detecting a problem.
 */
public final class FlywheelControl {

    public enum State {
        OFF,
        FULL_POWER,
        HOLDING,
        FAULT
    }

    static final double GIVE_UP_S = 4.0;
    static final double MUST_MOVE_S = 1.0;
    static final double MOVING_RPM = 100.0;

    private State state = State.OFF;
    private double fullPowerSinceS;
    private double unreachableRpm = Double.NaN;

    public State state() {
        return state;
    }

    public State update(
            boolean on,
            double targetRpm,
            double rpm,
            double nowS,
            double belowRpm,
            double endsRpm
    ) {

        if (!on) {
            state = State.OFF;
            unreachableRpm = Double.NaN;
            return state;
        }

        switch (state) {

            case HOLDING:
            case OFF:

                if (state == State.HOLDING
                        && rpm >= targetRpm - endGap(belowRpm, endsRpm)) {
                    unreachableRpm = Double.NaN;
                }

                chooseFullPowerOrHolding(
                        targetRpm, rpm, nowS, belowRpm
                );
                break;

            case FULL_POWER:

                checkFullPower(
                        targetRpm, rpm, nowS, belowRpm, endsRpm
                );
                break;

            case FAULT:
                break;
        }

        return state;
    }

    private void chooseFullPowerOrHolding(
            double targetRpm,
            double rpm,
            double nowS,
            double belowRpm
    ) {

        boolean farBelow =
                belowRpm > 0 && rpm <= targetRpm - belowRpm;

        if (farBelow && targetRpm != unreachableRpm) {
            state = State.FULL_POWER;
            fullPowerSinceS = nowS;
        } else {
            state = State.HOLDING;
        }
    }

    private static double endGap(
            double belowRpm,
            double endsRpm
    ) {
        return endsRpm < belowRpm
                ? Math.max(0.0, endsRpm)
                : belowRpm / 2.0;
    }

    private void checkFullPower(
            double targetRpm,
            double rpm,
            double nowS,
            double belowRpm,
            double endsRpm
    ) {

        double elapsed = nowS - fullPowerSinceS;

        if (belowRpm <= 0
                || rpm >= targetRpm - endGap(belowRpm, endsRpm)) {

            state = State.HOLDING;

        } else if (elapsed >= MUST_MOVE_S && rpm < MOVING_RPM) {

            state = State.FAULT;

        } else if (elapsed > GIVE_UP_S) {

            unreachableRpm = targetRpm;
            state = State.HOLDING;
        }
    }
}