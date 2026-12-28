package org.firstinspires.ftc.teamcode.tuning;

/**
 * One test of one set of gains: let the wheel slow down, speed it up, hold, cut the power until the
 * speed dips like it does after a shot, and see how it recovers. Every step has a time limit.
 */
final class SpinUpTrial {
    enum Step { SLOWING_DOWN, SPEEDING_UP, CREEPING, HOLDING, POWER_CUT, RECOVERING, FINISHED }

    /** Each test starts from below this fraction of the target. The wheel coasts, so lower is slower. */
    static final double START_FRACTION = 0.92;
    static final double SLOW_DOWN_MAX_S = 60.0;
    /** I builds up during a long spin-up and can overshoot badly, so gains with I start from lower. */
    static final double LOW_START_FRACTION = 0.25;
    static final double LOW_SLOW_DOWN_MAX_S = 12.0;
    static final double SPEED_UP_MAX_S = 8.0;
    /** The cut ends when the speed is down by twice the ready band, or after this long. */
    static final double POWER_CUT_MAX_S = 0.6;
    static final double RECOVER_MIN_S = 0.3;
    /** A heavy wheel is still creeping up when it first gets close. Measuring waits until its speed
     *  changes less than CREEP_RPM in CREEP_CHECK_S, or CREEP_MAX_S has passed. */
    static final double CREEP_CHECK_S = 0.4;
    static final double CREEP_RPM = 15;
    static final double CREEP_MAX_S = 5.0;
    static final double RECOVER_MAX_S = 4.0;
    /** Speed must stay in the ready band this long to count as settled. */
    static final double STAY_S = 0.2;

    private final MotorCommand spin;
    private final double target;
    private final double readyWithin;
    private final double holdS;
    private final double tooFast;
    private final double startBelow;
    private final double slowDownMaxS;

    private Step step = Step.SLOWING_DOWN;
    private double stepStart = Double.NaN;
    private double lastOutside;
    private double holdStartTicks;
    private double creepCheckS;
    private double creepRpm;
    private double lowest = Double.MAX_VALUE;
    private double highest = -Double.MAX_VALUE;
    private double peak = 0;

    // Results.
    private String problem = "";
    private double settleS = SPEED_UP_MAX_S;
    private double recoveryS = RECOVER_MAX_S;
    private double meanRpm = 0;

    SpinUpTrial(double targetRpm, MotorCommand.Gains gains, double readyWithinRpm, double holdS,
                boolean lowStart) {
        this.spin = MotorCommand.holdSpeed(targetRpm, gains);
        this.target = targetRpm;
        this.readyWithin = readyWithinRpm;
        this.holdS = holdS;
        this.startBelow = targetRpm * (lowStart ? LOW_START_FRACTION : START_FRACTION);
        this.slowDownMaxS = lowStart ? LOW_SLOW_DOWN_MAX_S : SLOW_DOWN_MAX_S;
        this.tooFast = tooFastRpm(targetRpm, gains);
    }

    /** Above target * (1 + F/P) the hub itself would push backwards. Cut the power before that. */
    static double tooFastRpm(double targetRpm, MotorCommand.Gains gains) {
        double reverseAt = gains.p > 0 ? gains.f / gains.p : 1.0;
        return targetRpm * (1 + Math.min(0.15, 0.8 * reverseAt));
    }

    MotorCommand update(double nowS, double ticks, double rpm, double hubRpm, double ticksPerRev) {
        if (Double.isNaN(stepStart)) goTo(Step.SLOWING_DOWN, nowS);
        if (step == Step.SPEEDING_UP || step == Step.CREEPING || step == Step.HOLDING || step == Step.RECOVERING) {
            peak = Math.max(peak, rpm);
            if (Math.abs(rpm - target) > readyWithin) lastOutside = nowS;
            if (hubRpm > tooFast || rpm > tooFast) return stop("overshot the target", nowS);
        }
        double time = nowS - stepStart;
        switch (step) {
            case SLOWING_DOWN: return slowDown(nowS, rpm, time);
            case SPEEDING_UP: return speedUp(nowS, rpm, time);
            case CREEPING: return creep(nowS, ticks, rpm, time);
            case HOLDING: return hold(nowS, ticks, rpm, time, ticksPerRev);
            case POWER_CUT: return cutPower(nowS, rpm, time);
            case RECOVERING: return recover(nowS, time);
            default: return MotorCommand.OFF;
        }
    }

    private MotorCommand slowDown(double nowS, double rpm, double time) {
        if (rpm < startBelow) return goTo(Step.SPEEDING_UP, nowS);
        if (time > slowDownMaxS) return stop("the wheel would not slow down", nowS);
        return MotorCommand.OFF;
    }

    private MotorCommand speedUp(double nowS, double rpm, double time) {
        boolean settled = nowS - lastOutside >= STAY_S;
        if (settled) settleS = lastOutside - stepStart;
        if (settled || time > SPEED_UP_MAX_S) {
            if (!settled) problem = "never got up to speed";
            creepCheckS = nowS;
            creepRpm = rpm;
            return goTo(Step.CREEPING, nowS);
        }
        return spin;
    }

    private MotorCommand creep(double nowS, double ticks, double rpm, double time) {
        if (nowS - creepCheckS < CREEP_CHECK_S) return spin;
        boolean steady = Math.abs(rpm - creepRpm) < CREEP_RPM;
        creepCheckS = nowS;
        creepRpm = rpm;
        if (!steady && time < CREEP_MAX_S) return spin;
        holdStartTicks = ticks;
        return goTo(Step.HOLDING, nowS);
    }

    private MotorCommand hold(double nowS, double ticks, double rpm, double time, double ticksPerRev) {
        lowest = Math.min(lowest, rpm);
        highest = Math.max(highest, rpm);
        if (time < holdS) return spin;
        meanRpm = (ticks - holdStartTicks) / time * 60.0 / ticksPerRev;
        return goTo(Step.POWER_CUT, nowS);
    }

    private MotorCommand cutPower(double nowS, double rpm, double time) {
        boolean dipped = rpm < target - 2 * readyWithin;
        return dipped || time > POWER_CUT_MAX_S ? goTo(Step.RECOVERING, nowS) : MotorCommand.OFF;
    }

    private MotorCommand recover(double nowS, double time) {
        boolean settled = nowS - lastOutside >= STAY_S;
        if (time >= RECOVER_MIN_S && settled) {
            recoveryS = Math.max(0, lastOutside - stepStart);
            return goTo(Step.FINISHED, nowS);
        }
        if (time > RECOVER_MAX_S) return stop("did not recover after a power cut", nowS);
        return spin;
    }

    private MotorCommand stop(String why, double nowS) {
        if (problem.isEmpty()) problem = why;
        return goTo(Step.FINISHED, nowS);
    }

    private MotorCommand goTo(Step next, double nowS) {
        step = next;
        stepStart = nowS;
        if (next == Step.SPEEDING_UP || next == Step.RECOVERING) lastOutside = nowS;
        boolean powered = next == Step.SPEEDING_UP || next == Step.CREEPING || next == Step.HOLDING || next == Step.RECOVERING;
        return powered ? spin : MotorCommand.OFF;
    }

    boolean finished() { return step == Step.FINISHED; }
    Step step() { return step; }
    double targetRpm() { return target; }
    MotorCommand.Gains gains() { return spin.gains; }
    /** Positive means too slow. Only valid if the hold finished. */
    double meanErrorRpm() { return target - meanRpm; }
    boolean measuredHold() { return meanRpm > 0; }
    double overshootRpm() { return Math.max(0, peak - target); }
    double rippleRpm() { return highest > lowest ? highest - lowest : 0; }

    /** "" if these gains are good enough to use. */
    String problem() {
        if (!problem.isEmpty()) return problem;
        if (overshootRpm() > readyWithin) return "overshot the target";
        if (rippleRpm() > readyWithin) return "the speed was not steady";
        if (lowest < target - readyWithin) return "the speed dropped while holding";
        return "";
    }

    boolean good() { return finished() && problem().isEmpty(); }

    /** Lower is better: seconds to settle and recover, plus a penalty for overshoot and ripple. */
    double score() {
        return settleS + recoveryS + 0.3 * (overshootRpm() + rippleRpm()) / readyWithin;
    }
}
