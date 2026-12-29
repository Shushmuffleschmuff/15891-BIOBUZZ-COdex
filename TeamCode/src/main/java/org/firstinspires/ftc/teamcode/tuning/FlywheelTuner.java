package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.tuning.MotorCommand.Gains;

import java.util.Locale;

/**
 * Finds P, I, D and F for the two shooter motors, one at a time. It has no robot code in it: give
 * update() the readings, and do what the returned command says. That lets the tests run it on a
 * simulated flywheel.
 *
 * CHECK_BATTERY, MEASURE_TOP_SPEED, SET_F, SEARCH_P, (TRIM_D_AND_I), VERIFY, TUNE_FULL_POWER,
 * NEXT_MOTOR, then the same for the second motor, then DONE. Any problem goes to FAILED, B goes to
 * ABORTED. TUNE_FULL_POWER is a bonus: if it finds nothing, the PIDF is still kept.
 */
public final class FlywheelTuner {
    public enum Motor { LOWER, UPPER }

    /** Each working state has its own time limit, in seconds. Passing it means FAILED. */
    public enum State {
        CHECK_BATTERY(3), MEASURE_TOP_SPEED(25), SET_F(100), SEARCH_P(150), TRIM_D_AND_I(100),
        VERIFY(120), TUNE_FULL_POWER(60), NEXT_MOTOR(2), DONE(0), FAILED(0), ABORTED(0);

        final double limitS;

        State(double limitS) { this.limitS = limitS; }

        public boolean isOver() { return this == DONE || this == FAILED || this == ABORTED; }
    }

    /** The hub's full power as a number. F = full power / top speed in ticks per second. */
    static final double HUB_FULL_POWER = 32767.0;
    static final double TIME_LIMIT_S = 300.0;

    static final double MIN_RESTING_VOLTS = 10.5;
    static final double MIN_RUNNING_VOLTS = 8.0;
    static final double LOW_VOLTS_MAX_S = 1.0;
    static final double BATTERY_CHECK_S = 0.5;

    static final double ENCODER_SILENT_MAX_S = 1.2;
    static final double BACKWARDS_TICKS = 56;

    /** Tuning needs this much spare speed. With less, it tunes at a lower speed instead of stopping. */
    static final double SPEED_MARGIN = 1.10;
    static final double STEADY_CHECK_S = 0.5;
    static final double STEADY_FRACTION = 0.004;
    /** A heavy wheel may still be creeping up after this long. That is close enough. */
    static final double TOP_SPEED_MAX_S = 20.0;
    /** A wheel this much slower than its target has something wrong with it. */
    static final double TOO_SLOW_FRACTION = 0.5;
    static final int SET_F_TRIES = 4;

    /** P values to try, as multiples of F. Each is double the last. */
    static final double[] P_STEPS = {0.5, 1, 2, 4, 8};
    /** If the next P up was bad, use this much of the best one, to stay clear of the edge. */
    static final double P_BACK_OFF = 0.8;
    static final double HOLD_S = 1.0;
    static final double VERIFY_HOLD_S = 2.0;
    static final int VERIFY_PASSES = 2;
    static final int VERIFY_RETRIES = 4;

    /** Hand-over points to try, RPM below target. Safest first. */
    static final double[] FULL_POWER_ENDS_STEPS = {600, 300, 150, 75};
    /** Each full-power test starts this far below the target. */
    static final double FULL_POWER_START_RPM = 900;
    /** FULL_POWER_BELOW_RPM stays at least this much larger than FULL_POWER_ENDS_RPM. */
    static final double FULL_POWER_GAP_RPM = 100;
    /** Stop these tests before the hard limits, so running out of time never loses the PIDF. */
    static final double FULL_POWER_TIME_S = 50.0;
    static final double FULL_POWER_LATEST_S = 290.0;

    private enum Trim { D, I, SMALL_I }

    private final double lowerTarget;
    private final double upperTarget;
    private final double ticksPerRev;
    private final double readyWithin;
    private final double oldFullPowerBelow;
    private final double oldFullPowerEnds;
    private final SpeedMeter meter;
    private final Gains[] results = new Gains[Motor.values().length];

    private State state = State.CHECK_BATTERY;
    private Motor motor;
    private String message = "";
    private double startS = Double.NaN;
    private double stateStart;
    private double now;

    // Latest readings.
    private double ticks;
    private double rpm;
    private double hubRpm;
    private double volts;

    // Safety checks.
    private MotorCommand last = MotorCommand.OFF;
    private double lastMovedS;
    private double furthestTicks;
    private double voltsOkS;

    // The tune of the current motor.
    private double motorStart;
    private double motorBudgetS;
    private double steadyCheckS;
    private double steadyCheckRpm;
    private double f;
    private int pStep;
    private SpinUpTrial trial;
    private SpinUpTrial best;
    private Gains chosen;
    private Trim trim;
    private int passes;
    private int verifyRetries;
    private int setFTries;
    /** The speed this motor is tuned at: its target, or lower if it cannot get there. */
    private double tuneRpm;
    private String slowNote = "";

    // Bang-bang. The two settings are shared, so the safer (larger) hand-over of the wheels is used.
    private FullPowerTrial fullTrial;
    private FullPowerTrial bestFull;
    private int fullStep;
    private double sharedEnds = 0;
    private boolean fullPowerMissed = false;

    /**
     * A target of NaN means that motor is missing and is skipped. The last two are the bang-bang
     * settings in use now; they are kept if no better ones are found, and 0 or less for
     * fullPowerBelowRpm means bang-bang is switched off.
     */
    public FlywheelTuner(double lowerTargetRpm, double upperTargetRpm, double ticksPerRev,
                         double readyWithinRpm, double fullPowerBelowRpm, double fullPowerEndsRpm) {
        this.lowerTarget = lowerTargetRpm;
        this.upperTarget = upperTargetRpm;
        this.ticksPerRev = ticksPerRev;
        this.readyWithin = readyWithinRpm;
        this.oldFullPowerBelow = fullPowerBelowRpm;
        this.oldFullPowerEnds = fullPowerEndsRpm;
        this.meter = new SpeedMeter(ticksPerRev);
        this.motor = Double.isNaN(lowerTargetRpm) ? Motor.UPPER : Motor.LOWER;
    }

    /**
     * Call once per loop with the readings of motor(), then send the command to that same motor
     * (read motor() before calling this).
     */
    public MotorCommand update(double nowS, double positionTicks, double hubSpeedRpm, double batteryVolts) {
        if (state.isOver()) return MotorCommand.OFF;
        if (Double.isNaN(nowS)) return fail("The clock is not working.");
        now = nowS;
        if (Double.isNaN(startS)) {
            startS = nowS;
            if (Double.isNaN(lowerTarget) && Double.isNaN(upperTarget)) return fail("A shooter motor was not found. Both are needed. Check the configuration names.");
            startMotor();
        }
        ticks = positionTicks;
        hubRpm = hubSpeedRpm;
        volts = batteryVolts;
        meter.add(now, ticks);
        rpm = meter.rpm();

        String danger = findDanger();
        last = danger.isEmpty() ? runState() : fail(danger);
        return last;
    }

    public void abort() {
        if (state.isOver()) return;
        state = State.ABORTED;
        message = "Stopped by the driver. Old values kept.";
        last = MotorCommand.OFF;
    }

    private MotorCommand runState() {
        switch (state) {
            case CHECK_BATTERY: return checkBattery();
            case MEASURE_TOP_SPEED: return measureTopSpeed();
            case SET_F: return setF();
            case SEARCH_P: return searchP();
            case TRIM_D_AND_I: return trimDAndI();
            case VERIFY: return verify();
            case TUNE_FULL_POWER: return tuneFullPower();
            case NEXT_MOTOR: return nextMotor();
            default: return MotorCommand.OFF;
        }
    }

    // ---------------------------------------------------------------- one method per state

    private MotorCommand checkBattery() {
        if (timeInState() < BATTERY_CHECK_S) return MotorCommand.OFF;
        if (!(volts >= MIN_RESTING_VOLTS)) {
            return fail(text("Battery is %.1f V. Use one above %.1f V.", volts, MIN_RESTING_VOLTS));
        }
        steadyCheckS = now;
        steadyCheckRpm = 0;
        return goTo(State.MEASURE_TOP_SPEED, MotorCommand.FULL_POWER);
    }

    /** Full power until the speed stops rising. */
    private MotorCommand measureTopSpeed() {
        if (now - steadyCheckS < STEADY_CHECK_S) return MotorCommand.FULL_POWER;
        boolean steady = rpm > 0 && rpm - steadyCheckRpm < STEADY_FRACTION * rpm;
        steadyCheckS = now;
        steadyCheckRpm = rpm;
        if (!steady && timeInState() < TOP_SPEED_MAX_S) return MotorCommand.FULL_POWER;

        if (rpm < target() * TOO_SLOW_FRACTION) {
            return fail(text("%s only reaches %.0f RPM at full power and its target is %.0f. Check for rubbing.",
                    motor, rpm, target()));
        }
        if (rpm < target() * SPEED_MARGIN) {
            slowNote += text(" %s tops out at %.0f RPM, so it was tuned at %.0f, not %.0f.",
                    motor, rpm, rpm / SPEED_MARGIN, target());
            tuneRpm = rpm / SPEED_MARGIN;
        }
        f = HUB_FULL_POWER / (rpm * ticksPerRev / 60.0);
        startTrial(new Gains(f, 0, 0, f), HOLD_S);
        return goTo(State.SET_F, MotorCommand.OFF);
    }

    /** Friction means F from top speed is a little low. One hold shows how much P had to add. */
    private MotorCommand setF() {
        MotorCommand command = runTrial();
        if (!trial.finished()) return command;
        if (!trial.measuredHold()) {
            if (++setFTries >= SET_F_TRIES) return fail("Could not set F: " + trial.problem() + ".");
            f *= 0.9; // too fast: the measured top speed was a little low
            startTrial(new Gains(f, 0, 0, f), HOLD_S);
            return MotorCommand.OFF;
        }
        f = correctedF(trial);
        pStep = 0;
        best = null;
        startTrial(new Gains(P_STEPS[0] * f, 0, 0, f), HOLD_S);
        return goTo(State.SEARCH_P, MotorCommand.OFF);
    }

    /** Keep doubling P until it goes wrong, then keep the best. */
    private MotorCommand searchP() {
        MotorCommand command = runTrial();
        if (!trial.finished()) return command;

        boolean tooMuch = best != null && !trial.good();
        if (trial.good() && (best == null || trial.score() < 0.95 * best.score())) best = trial;

        pStep++;
        boolean timeLeft = now - motorStart < 0.55 * motorBudgetS;
        if (!tooMuch && pStep < P_STEPS.length && timeLeft) {
            startTrial(new Gains(P_STEPS[pStep] * f, 0, 0, f), HOLD_S);
            return MotorCommand.OFF;
        }
        if (best == null) return fail("No P value worked: " + trial.problem() + ".");

        f = correctedF(best);
        chosen = new Gains(best.gains().p * (tooMuch ? P_BACK_OFF : 1.0), 0, 0, f);
        trim = null;
        return startNextTrim() ? goTo(State.TRIM_D_AND_I, MotorCommand.OFF) : startVerify();
    }

    /** Try a D, then an I, only if they are needed. Keep each only if the wheel still behaves. */
    private MotorCommand trimDAndI() {
        MotorCommand command = runTrial();
        if (!trial.finished()) return command;
        // I helps when the battery sags later, which this test cannot show, so it only has to do no harm.
        double allowed = trim == Trim.D ? 0.95 * best.score() : best.score() + 0.3;
        boolean keep = trial.good() && trial.score() < allowed;
        if (keep) {
            chosen = trial.gains();
            best = trial;
        }
        boolean finished = keep && trim != Trim.D;
        return !finished && startNextTrim() ? MotorCommand.OFF : startVerify();
    }

    /** The final gains must pass twice in a row. Each retry uses a gentler P. */
    private MotorCommand verify() {
        MotorCommand command = runTrial();
        if (!trial.finished()) return command;
        if (trial.good() && Math.abs(trial.meanErrorRpm()) <= readyWithin / 2) {
            passes++;
        } else if (verifyRetries < VERIFY_RETRIES) {
            verifyRetries++;
            passes = 0;
            chosen = new Gains(chosen.p * 0.7, chosen.i * 0.7, chosen.d * 0.7, chosen.f);
        } else {
            String why = trial.problem().isEmpty() ? "the average speed was off" : trial.problem();
            return fail("The final check failed: " + why + ".");
        }
        if (passes < VERIFY_PASSES) {
            startTrial(chosen, VERIFY_HOLD_S);
            return MotorCommand.OFF;
        }
        results[motor.ordinal()] = rounded(chosen);
        fullStep = -1;
        bestFull = null;
        if (oldFullPowerBelow <= 0 || !startNextFullTrial()) return finishFullPower();
        return goTo(State.TUNE_FULL_POWER, MotorCommand.OFF);
    }

    /** Hand over to the PIDF later and later until it stops helping, then keep the best. */
    private MotorCommand tuneFullPower() {
        boolean outOfTime = timeInState() > FULL_POWER_TIME_S || now - startS > FULL_POWER_LATEST_S
                || now - motorStart > motorBudgetS;   // never use up the next motor's time
        if (outOfTime) return finishFullPower();
        MotorCommand command = fullTrial.update(now, rpm, hubRpm);
        if (!fullTrial.finished()) return command;
        // Stop when it overshoots, or when handing over later is no quicker (keep the safer one).
        boolean quicker = bestFull == null || fullTrial.settleS() < bestFull.settleS() - 0.02;
        if (!fullTrial.good() || !quicker) return finishFullPower();
        bestFull = fullTrial;
        return startNextFullTrial() ? MotorCommand.OFF : finishFullPower();
    }

    private MotorCommand nextMotor() {
        if (motor == Motor.LOWER && !Double.isNaN(upperTarget)) {
            motor = Motor.UPPER;
            startMotor();
            return MotorCommand.OFF;
        }
        message = "Finished. " + fullPowerNote() + slowNote;
        return goTo(State.DONE, MotorCommand.OFF);
    }

    // ---------------------------------------------------------------- safety

    /** Runs every loop in every state. Returns "" if all is well. */
    private String findDanger() {
        if (now - startS > TIME_LIMIT_S) return "Took longer than 5 minutes.";
        if (timeInState() > state.limitS) return "Took too long in " + state + ".";

        if (volts >= MIN_RUNNING_VOLTS) voltsOkS = now;
        if (now - voltsOkS > LOW_VOLTS_MAX_S) return text("Battery dropped to %.1f V. Charge it.", volts);

        if (Double.isNaN(ticks)) return "The encoder reads nothing. Check its cable.";
        if (!last.powered()) {
            furthestTicks = ticks;
            lastMovedS = now;
            return "";
        }
        if (ticks < furthestTicks - BACKWARDS_TICKS) {
            return "The encoder counts backwards. Check the motor wires and direction.";
        }
        if (ticks > furthestTicks) {
            furthestTicks = ticks;
            lastMovedS = now;
        }
        if (now - lastMovedS > ENCODER_SILENT_MAX_S) {
            return "The encoder reads nothing while powered. Check its cable and that the wheel is free.";
        }
        return "";
    }

    private MotorCommand fail(String why) {
        state = State.FAILED;
        message = why + " Old values kept.";
        last = MotorCommand.OFF;
        return last;
    }

    // ---------------------------------------------------------------- helpers

    private void startMotor() {
        meter.reset();
        last = MotorCommand.OFF;
        voltsOkS = now;
        passes = 0;
        verifyRetries = 0;
        setFTries = 0;
        tuneRpm = motor == Motor.LOWER ? lowerTarget : upperTarget;
        motorStart = now;
        boolean another = motor == Motor.LOWER && !Double.isNaN(upperTarget);
        motorBudgetS = (TIME_LIMIT_S - (now - startS)) / (another ? 2 : 1);
        goTo(State.CHECK_BATTERY, MotorCommand.OFF);
    }

    private MotorCommand startVerify() {
        startTrial(chosen, VERIFY_HOLD_S);
        return goTo(State.VERIFY, MotorCommand.OFF);
    }

    /** Starts the next D or I trial that is needed. False if there is nothing (more) to try. */
    private boolean startNextTrim() {
        if (now - motorStart > 0.7 * motorBudgetS) return false;
        if (trim == null) {
            trim = Trim.D;
            if (best.overshootRpm() > readyWithin / 2 || best.rippleRpm() > readyWithin / 2) {
                startTrial(new Gains(chosen.p, 0, 0.2 * chosen.p, chosen.f), HOLD_S);
                return true;
            }
        }
        if (trim == Trim.D) {
            trim = Trim.I;
            // How far the speed would drop if the battery lost 10 % and only P fought it.
            double sagRpm = 0.10 * target() / (1 + chosen.p / chosen.f);
            if (sagRpm <= readyWithin) return false;
            startTrial(new Gains(chosen.p, 0.05 * chosen.p, chosen.d, chosen.f), HOLD_S);
            return true;
        }
        if (trim == Trim.I) {
            trim = Trim.SMALL_I;
            startTrial(new Gains(chosen.p, 0.0125 * chosen.p, chosen.d, chosen.f), HOLD_S);
            return true;
        }
        return false;
    }

    /** False if there is no hand-over point left to try, or it is the next motor's turn. */
    private boolean startNextFullTrial() {
        if (now - motorStart > motorBudgetS) return false;
        double startBelow = Math.max(target() - FULL_POWER_START_RPM, 0.4 * target());
        do {
            fullStep++;
            if (fullStep >= FULL_POWER_ENDS_STEPS.length) return false;
        } while (target() - FULL_POWER_ENDS_STEPS[fullStep] < startBelow + 200);
        fullTrial = new FullPowerTrial(target(), results[motor.ordinal()], startBelow,
                FULL_POWER_ENDS_STEPS[fullStep], readyWithin);
        return true;
    }

    private MotorCommand finishFullPower() {
        if (bestFull == null) fullPowerMissed = true;
        else sharedEnds = Math.max(sharedEnds, bestFull.endsRpm());
        return goTo(State.NEXT_MOTOR, MotorCommand.OFF);
    }

    private String fullPowerNote() {
        if (oldFullPowerBelow <= 0) return "Bang-bang is switched off, so it was not tuned.";
        return fullPowerTuned() ? "PIDF and bang-bang tuned."
                : "PIDF tuned. No tested bang-bang setting for every motor, so the old ones are kept.";
    }

    private void startTrial(Gains gains, double holdS) {
        trial = new SpinUpTrial(target(), gains, readyWithin, holdS, gains.i > 0);
    }

    private MotorCommand runTrial() {
        return trial.update(now, ticks, rpm, hubRpm, ticksPerRev);
    }

    /** The F that would have held the target alone, with P adding nothing. */
    private static double correctedF(SpinUpTrial t) {
        return t.gains().f + t.gains().p * t.meanErrorRpm() / t.targetRpm();
    }

    private MotorCommand goTo(State next, MotorCommand command) {
        state = next;
        stateStart = now;
        return command;
    }

    private double timeInState() { return now - stateStart; }

    private double target() { return tuneRpm; }

    /** Two decimals, so the pasted numbers are exactly the ones applied. */
    private static Gains rounded(Gains g) {
        return new Gains(round(g.p), round(g.i), round(g.d), round(g.f));
    }

    private static double round(double v) { return Math.round(v * 100.0) / 100.0; }

    private static String text(String format, Object... args) {
        return String.format(Locale.ROOT, format, args);
    }

    // ---------------------------------------------------------------- for the screen

    public State state() { return state; }
    /** The motor being tuned. */
    public Motor motor() { return motor; }
    /** Why it finished. "" while running. */
    public String message() { return message; }
    /** The finished gains, or null if that motor was skipped or not finished. */
    public Gains result(Motor which) { return results[which.ordinal()]; }
    /** True if every motor found a good hand-over point. */
    public boolean fullPowerTuned() { return sharedEnds > 0 && !fullPowerMissed; }
    /** Both keep their old value unless fullPowerTuned(). */
    public double fullPowerEndsRpm() { return fullPowerTuned() ? sharedEnds : oldFullPowerEnds; }
    public double fullPowerBelowRpm() {
        return fullPowerTuned() ? Math.max(oldFullPowerBelow, sharedEnds + FULL_POWER_GAP_RPM)
                : oldFullPowerBelow;
    }
    public double measuredRpm() { return rpm; }
    public double elapsedS() { return Double.isNaN(startS) ? 0 : now - startS; }
    /** The speed being asked for right now. 0 when unpowered or at full power. */
    public double commandedRpm() { return last.rpm; }

    /** What is happening inside the current state, for example "P 23.40 ... HOLDING". */
    public String detail() {
        if (state == State.TUNE_FULL_POWER) {
            return text("Full power until %.0f RPM below target, %s", fullTrial.endsRpm(), fullTrial.step());
        }
        boolean testing = state == State.SET_F || state == State.SEARCH_P
                || state == State.TRIM_D_AND_I || state == State.VERIFY;
        if (!testing) return "";
        Gains g = trial.gains();
        return text("P %.2f  I %.2f  D %.2f  F %.2f, %s", g.p, g.i, g.d, g.f, trial.step());
    }

    /** Lines to paste into Config.Flywheel. */
    public String pasteBlock() {
        StringBuilder out = new StringBuilder();
        for (Motor m : Motor.values()) {
            Gains g = result(m);
            if (g == null) continue;
            out.append(text("public static double %1$s_P = %2$.2f;\npublic static double %1$s_I = %3$.2f;\n"
                    + "public static double %1$s_D = %4$.2f;\npublic static double %1$s_F = %5$.2f;\n",
                    m, g.p, g.i, g.d, g.f));
        }
        out.append(text("public static double FULL_POWER_BELOW_RPM = %.1f;\n", fullPowerBelowRpm()));
        out.append(text("public static double FULL_POWER_ENDS_RPM = %.1f;\n", fullPowerEndsRpm()));
        return out.toString();
    }
}
