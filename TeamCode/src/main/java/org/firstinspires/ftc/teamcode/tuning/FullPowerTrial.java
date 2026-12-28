package org.firstinspires.ftc.teamcode.tuning;

/**
 * One test of the bang-bang spin-up: coast down, full power until the hub's speed reading is within
 * endsRpm of the target, then the PIDF takes over. This is the same hand-over TeleOp uses. Every step
 * has a time limit.
 */
final class FullPowerTrial {
    enum Step { SLOWING_DOWN, FULL_POWER, SETTLING, FINISHED }

    static final double SLOW_DOWN_MAX_S = 30.0;
    static final double FULL_POWER_MAX_S = 8.0;
    static final double SETTLE_MAX_S = 1.5;
    /** Speed must stay in the ready band this long to count as settled. */
    static final double STAY_S = 0.3;

    private final MotorCommand hold;
    private final double target;
    private final double startBelow;
    private final double endsRpm;
    private final double readyWithin;
    private final double tooFast;

    private Step step = Step.SLOWING_DOWN;
    private double stepStart = Double.NaN;
    private double powerOnS;
    private double lastOutside;
    private double peak = 0;
    private double settleS = Double.NaN;

    FullPowerTrial(double targetRpm, MotorCommand.Gains gains, double startBelowRpm, double endsRpm,
                   double readyWithinRpm) {
        this.hold = MotorCommand.holdSpeed(targetRpm, gains);
        this.target = targetRpm;
        this.startBelow = startBelowRpm;
        this.endsRpm = endsRpm;
        this.readyWithin = readyWithinRpm;
        this.tooFast = SpinUpTrial.tooFastRpm(targetRpm, gains);
    }

    MotorCommand update(double nowS, double rpm, double hubRpm) {
        if (Double.isNaN(stepStart)) goTo(Step.SLOWING_DOWN, nowS);
        if (step == Step.FULL_POWER || step == Step.SETTLING) {
            peak = Math.max(peak, rpm);
            if (Math.abs(rpm - target) > readyWithin) lastOutside = nowS;
            if (rpm > tooFast || hubRpm > tooFast) return finish(nowS);
        }
        double time = nowS - stepStart;
        switch (step) {
            case SLOWING_DOWN: return slowDown(nowS, rpm, time);
            case FULL_POWER: return fullPower(nowS, hubRpm, time);
            case SETTLING: return settle(nowS, time);
            default: return MotorCommand.OFF;
        }
    }

    private MotorCommand slowDown(double nowS, double rpm, double time) {
        if (time > SLOW_DOWN_MAX_S) return finish(nowS);
        if (rpm >= startBelow) return MotorCommand.OFF;
        powerOnS = nowS;
        lastOutside = nowS;
        goTo(Step.FULL_POWER, nowS);
        return MotorCommand.FULL_POWER;
    }

    private MotorCommand fullPower(double nowS, double hubRpm, double time) {
        if (time > FULL_POWER_MAX_S) return finish(nowS);
        if (!(hubRpm >= target - endsRpm)) return MotorCommand.FULL_POWER;
        goTo(Step.SETTLING, nowS);
        return hold;
    }

    private MotorCommand settle(double nowS, double time) {
        // Watch for the whole STAY_S after the hand-over too, so a late overshoot is seen.
        if (time >= STAY_S && nowS - lastOutside >= STAY_S) {
            settleS = lastOutside - powerOnS;
            return finish(nowS);
        }
        return time > SETTLE_MAX_S ? finish(nowS) : hold;
    }

    private MotorCommand finish(double nowS) {
        goTo(Step.FINISHED, nowS);
        return MotorCommand.OFF;
    }

    private void goTo(Step next, double nowS) {
        step = next;
        stepStart = nowS;
    }

    boolean finished() { return step == Step.FINISHED; }
    Step step() { return step; }
    double endsRpm() { return endsRpm; }
    double settleS() { return settleS; }

    /**
     * Settled, with overshoot under half the ready band. The other half is spare: the hub updates its
     * speed only every 50 ms or so, so the hand-over comes a little later on some spin-ups.
     */
    boolean good() { return !Double.isNaN(settleS) && peak - target <= readyWithin / 2; }
}
