package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.tuning.FlywheelTuner.Motor;
import org.firstinspires.ftc.teamcode.tuning.FlywheelTuner.State;
import org.junit.Test;

import java.util.Random;

public class FlywheelTunerTest {
    private static final double LOWER_TARGET = 3500;
    private static final double UPPER_TARGET = 4150;
    private static final double READY = Config.Flywheel.READY_WITHIN_RPM;

    private FlywheelSim lower = new FlywheelSim(6000, 0.8, 0.05);
    private FlywheelSim upper = new FlywheelSim(5400, 1.6, 0.09);
    private MotorCommand last = MotorCommand.OFF;

    private static FlywheelTuner tuner(double lowerRpm, double upperRpm) {
        return new FlywheelTuner(lowerRpm, upperRpm, FlywheelSim.TICKS_PER_REV, READY, 300, 100);
    }

    /** Runs 8 ms robot loops until the tuner is over, or reaches stopAt. */
    private void run(FlywheelTuner t, State stopAt) {
        for (int loop = 0; loop < 310 / 0.008 && !t.state().isOver() && t.state() != stopAt; loop++) {
            boolean isLower = t.motor() == Motor.LOWER;
            FlywheelSim active = isLower ? lower : upper;
            FlywheelSim other = isLower ? upper : lower;
            last = t.update(active.time, active.ticks(), active.hubRpm(), active.volts());
            assertTrue(last.power >= 0 && last.rpm >= 0);
            for (int i = 0; i < 8; i++) {
                active.step(last);
                other.step(MotorCommand.OFF);
            }
        }
    }

    private void assertEndedSafely(FlywheelTuner t, State expected) {
        assertEquals(t.message(), expected, t.state());
        assertFalse(last.powered());
        assertEquals(MotorCommand.Kind.OFF, t.update(1000, 0, 0, 12.8).kind);
    }

    /** Runs the finished gains on a fresh wheel, from a standstill, and checks the real speed. */
    private static void assertHolds(FlywheelSim wheel, MotorCommand.Gains g, double target) {
        MotorCommand c = MotorCommand.holdSpeed(target, g);
        for (int i = 0; i < 6000; i++) wheel.step(c);
        for (int i = 0; i < 2000; i++) {
            wheel.step(c);
            assertEquals(target, wheel.rpm, READY);
        }
    }

    @Test public void tunesTwoDifferentMotorsInsideTheTimeLimit() {
        FlywheelTuner t = tuner(LOWER_TARGET, UPPER_TARGET);
        run(t, null);
        System.out.println("Both motors: " + t.elapsedS() + " s\n" + t.pasteBlock());
        assertEndedSafely(t, State.DONE);
        assertTrue(t.elapsedS() < FlywheelTuner.TIME_LIMIT_S);
        assertHolds(new FlywheelSim(6000, 0.8, 0.05), t.result(Motor.LOWER), LOWER_TARGET);
        assertHolds(new FlywheelSim(5400, 1.6, 0.09), t.result(Motor.UPPER), UPPER_TARGET);
        assertTrue(t.message(), t.fullPowerTuned());
        assertTrue(t.fullPowerBelowRpm() >= t.fullPowerEndsRpm() + 100);
        assertTrue(t.pasteBlock().contains("FULL_POWER_ENDS_RPM = "));
        assertTrue(t.pasteBlock().contains("FULL_POWER_BELOW_RPM = "));
        assertEquals("never drove backwards", 0, Math.min(lower.lowestOutput, upper.lowestOutput), 0);
    }

    @Test public void tunesManyKindsOfWheel() {
        for (double tau : new double[] {0.15, 0.3, 0.6, 1.2, 2.0}) {
            for (int hubMs : new int[] {50, 10}) {
                double friction = tau > 1 ? 0.05 : 0.12;
                String name = "tau " + tau + " hub " + hubMs + " ms";
                lower = new FlywheelSim(6000, tau, friction);
                lower.hubPeriodMs = hubMs;
                FlywheelTuner t = tuner(LOWER_TARGET, Double.NaN);
                run(t, null);
                System.out.println(name + " " + t.state() + " " + t.message() + " " + t.elapsedS() + " s "
                        + t.pasteBlock().replace("public static double LOWER_", "").replace("\n", " "));
                assertEquals(name + ": " + t.message(), State.DONE, t.state());
                FlywheelSim fresh = new FlywheelSim(6000, tau, friction);
                fresh.hubPeriodMs = hubMs;
                assertHolds(fresh, t.result(Motor.LOWER), LOWER_TARGET);
            }
        }
    }

    /** Same hand-over rule as TeleOp. ends below 0 means PIDF alone. Returns {settle s, peak RPM}. */
    private static double[] spinUp(FlywheelSim wheel, int offsetMs, MotorCommand.Gains g, double target,
                                   double below, double ends) {
        for (int i = 0; i < offsetMs; i++) wheel.step(MotorCommand.OFF);
        boolean full = false;
        double lastOutside = 0;
        double peak = 0;
        for (int ms = 0; ms < 8000; ms++) {
            if (ms % 8 == 0 && ends >= 0) {
                if (wheel.hubRpm() <= target - below) full = true;
                else if (wheel.hubRpm() >= target - ends) full = false;
            }
            wheel.step(full ? MotorCommand.FULL_POWER : MotorCommand.holdSpeed(target, g));
            if (Math.abs(wheel.rpm - target) > READY) lastOutside = ms / 1000.0;
            peak = Math.max(peak, wheel.rpm);
        }
        return new double[] {lastOutside, peak};
    }

    @Test public void bangBangWithTheTunedPidfIsNeverSlowerThanPidfAlone() {
        FlywheelTuner t = tuner(LOWER_TARGET, UPPER_TARGET);
        run(t, null);
        for (Motor m : Motor.values()) {
            double target = m == Motor.LOWER ? LOWER_TARGET : UPPER_TARGET;
            double with = 0;
            double without = 0;
            for (int offset = 0; offset < 50; offset += 5) {   // hub updates at any moment
                double[] a = spinUp(freshWheel(m), offset, t.result(m), target,
                        t.fullPowerBelowRpm(), t.fullPowerEndsRpm());
                double[] b = spinUp(freshWheel(m), offset, t.result(m), target, 0, -1);
                assertTrue(m + " peak " + a[1], a[1] <= target + READY);
                with += a[0] / 10;
                without += b[0] / 10;
            }
            System.out.println(m + " spin-up: bang-bang " + with + " s, PIDF alone " + without + " s");
            // A strong P already asks for full power this far below the target, so they can tie.
            assertTrue(m + " " + with + " vs " + without, with <= without + 0.001);
        }
    }

    private static FlywheelSim freshWheel(Motor m) {
        return m == Motor.LOWER ? new FlywheelSim(6000, 0.8, 0.05) : new FlywheelSim(5400, 1.6, 0.09);
    }

    /** If the full-power tests go wrong, the PIDF is still a success and bang-bang is unchanged. */
    @Test public void aFailedFullPowerStepKeepsThePidf() {
        FlywheelTuner t = reach(State.TUNE_FULL_POWER);
        lower.friction = 0.0001;   // now it will not coast down
        run(t, null);
        assertEndedSafely(t, State.DONE);
        assertNotNull(t.result(Motor.LOWER));
        assertFalse(t.fullPowerTuned());
        assertEquals(300, t.fullPowerBelowRpm(), 0);
        assertEquals(100, t.fullPowerEndsRpm(), 0);
        assertTrue(t.message(), t.message().contains("old ones are kept"));
    }

    /** Two heavy wheels leave no spare time. The bang-bang tests must not cost us the PIDF. */
    @Test public void fullPowerTestsNeverUseUpTheSecondMotorsTime() {
        lower = new FlywheelSim(6000, 1.6, 0.05);
        upper = new FlywheelSim(6000, 1.6, 0.05);
        FlywheelTuner t = tuner(LOWER_TARGET, UPPER_TARGET);
        run(t, null);
        System.out.println("Two heavy wheels: " + t.elapsedS() + " s, " + t.message());
        assertEndedSafely(t, State.DONE);
        assertNotNull(t.result(Motor.UPPER));
    }

    @Test public void bangBangSwitchedOffStaysOff() {
        FlywheelTuner t = new FlywheelTuner(LOWER_TARGET, Double.NaN, FlywheelSim.TICKS_PER_REV, READY, 0, 100);
        run(t, null);
        assertEndedSafely(t, State.DONE);
        assertEquals(0, t.fullPowerBelowRpm(), 0);
    }

    /** Two motors on one flywheel, at slow and fast robot loops. The numbers must also hold in TeleOp. */
    @Test public void tunesTheSharedFlywheelAtAnyLoopSpeed() {
        for (int loopMs : new int[] {8, 15, 25}) {
            for (double freeRpm : new double[] {5000, 6000}) {
                for (double tau : new double[] {0.3, 0.8, 2.0, 4.0}) {
                    String name = "loop " + loopMs + " ms, " + freeRpm + " RPM, tau " + tau;
                    lower = new FlywheelSim(freeRpm, tau, 0.06);
                    lower.robotLoopMs = loopMs;
                    FlywheelTuner t = tuner(3350, Double.NaN);
                    while (!t.state().isOver()) {
                        last = t.update(lower.time, lower.ticks(), lower.hubRpm(), lower.volts());
                        for (int i = 0; i < loopMs; i++) lower.step(last);
                    }
                    assertEquals(name + ": " + t.message(), State.DONE, t.state());
                    FlywheelSim fresh = new FlywheelSim(freeRpm, tau, 0.06);
                    fresh.robotLoopMs = loopMs;
                    assertHolds(fresh, t.result(Motor.LOWER), 3350);
                }
            }
        }
    }

    @Test public void fMatchesTheSdkScale() {
        FlywheelTuner t = tuner(LOWER_TARGET, Double.NaN);
        run(t, null);
        // Power this wheel needs at the target, divided by the target in ticks per second.
        double need = (LOWER_TARGET / 6000 + 0.05) * 32767 / (LOWER_TARGET * 28 / 60);
        assertEquals(need, t.result(Motor.LOWER).f, 0.05 * need);
    }

    @Test public void skipsAMissingMotor() {
        FlywheelTuner t = tuner(Double.NaN, UPPER_TARGET);
        run(t, null);
        assertEndedSafely(t, State.DONE);
        assertNull(t.result(Motor.LOWER));
        assertNotNull(t.result(Motor.UPPER));
        assertEquals(0, lower.rpm, 0);
    }

    @Test public void failsWithNoMotors() {
        FlywheelTuner t = tuner(Double.NaN, Double.NaN);
        run(t, null);
        assertEndedSafely(t, State.FAILED);
    }

    @Test public void deadEncoderStops() {
        lower.encoderSign = 0;
        FlywheelTuner t = tuner(LOWER_TARGET, UPPER_TARGET);
        run(t, null);
        assertEndedSafely(t, State.FAILED);
        assertTrue(t.message(), t.message().contains("reads nothing"));
        assertTrue(t.elapsedS() < 2);
        assertNull(t.result(Motor.LOWER));
    }

    @Test public void reversedEncoderStops() {
        lower.encoderSign = -1;
        FlywheelTuner t = tuner(LOWER_TARGET, UPPER_TARGET);
        run(t, null);
        assertEndedSafely(t, State.FAILED);
        assertTrue(t.message(), t.message().contains("backwards"));
        assertTrue(t.elapsedS() < 1.5);
        assertNull(t.result(Motor.LOWER));
    }

    @Test public void aTargetThatIsTooFastIsTunedAtALowerSpeed() {
        FlywheelTuner t = tuner(5600, Double.NaN);
        run(t, null);
        assertEndedSafely(t, State.DONE);
        assertTrue(t.message(), t.message().contains("tops out"));
        assertNotNull(t.result(Motor.LOWER));
    }

    @Test public void aWheelThatIsFarTooSlowStops() {
        FlywheelTuner t = tuner(13000, Double.NaN);
        run(t, null);
        assertEndedSafely(t, State.FAILED);
        assertTrue(t.message(), t.message().contains("rubbing"));
    }

    /** The first version gave up on most of these before it reached the target speed. */
    @Test public void finishesOnHeavyStiffAndWeaklyPoweredWheels() {
        for (double volts : new double[] {12.8, 12.0, 11.4}) {
            for (double freeRpm : new double[] {4400, 6000}) {
                for (double tau : new double[] {0.6, 3, 6}) {
                    for (double friction : new double[] {0.03, 0.10}) {
                        lower = new FlywheelSim(freeRpm, tau, friction);
                        lower.restingVolts = volts;
                        FlywheelTuner t = tuner(LOWER_TARGET, Double.NaN);
                        run(t, null);
                        assertEquals(volts + " V, " + freeRpm + " RPM, tau " + tau + ", friction " + friction
                                + ": " + t.message(), State.DONE, t.state());
                    }
                }
            }
        }
    }

    @Test public void lowBatteryNeverSpins() {
        lower.restingVolts = 10.0;
        FlywheelTuner t = tuner(LOWER_TARGET, UPPER_TARGET);
        run(t, null);
        assertEndedSafely(t, State.FAILED);
        assertTrue(t.message(), t.message().contains("Battery"));
        assertEquals(0, lower.rpm, 0);
    }

    @Test public void aFailedSecondMotorIsNotASuccess() {
        upper.encoderSign = 0;
        FlywheelTuner t = tuner(LOWER_TARGET, UPPER_TARGET);
        run(t, null);
        assertEndedSafely(t, State.FAILED);   // the OpMode only applies gains on DONE
        assertNull(t.result(Motor.UPPER));
    }

    @Test public void abortStopsInEveryState() {
        for (State s : State.values()) {
            if (s.isOver()) continue;
            FlywheelTuner t = reach(s);
            t.abort();
            last = t.update(lower.time + 0.01, lower.ticks(), lower.hubRpm(), 12.8);
            assertEndedSafely(t, State.ABORTED);
        }
    }

    /** Nothing may run forever: useless readings from any state still end it, with the power off. */
    @Test public void uselessReadingsAlwaysEndInEveryState() {
        for (State s : State.values()) {
            if (s.isOver()) continue;
            for (int kind = 0; kind < 7; kind++) {
                FlywheelTuner t = reach(s);
                double start = lower.time;
                double now = start;
                double ticks = lower.ticks();
                Random random = new Random(kind);
                while (!t.state().isOver() && now < start + 310) {
                    now += 0.02;
                    double hub = 0;
                    double volts = 12.8;
                    switch (kind) {
                        case 0: break;                                             // frozen
                        case 1: ticks = Double.NaN; hub = Double.NaN; break;       // no encoder
                        case 2: ticks = random.nextInt(100000); hub = 1e6; break;  // noise
                        case 3: ticks += 5; hub = 500; break;                      // slow for ever
                        case 4: ticks += 200; hub = 20000; break;                  // fast for ever
                        case 5: ticks -= 30; break;                                // backwards
                        default: ticks += 32; volts = Double.NaN; break;           // no battery reading
                    }
                    t.update(now, ticks, hub, volts);
                }
                assertTrue(s + ", reading " + kind + " stuck in " + t.state(), t.state().isOver());
                assertFalse(t.message().isEmpty());
                assertFalse(t.update(now + 1, ticks, 0, 12.8).powered());
            }
        }
    }

    @Test public void everyWorkingStateHasATimeLimit() {
        for (State s : State.values()) assertEquals(s.isOver(), s.limitS == 0);
    }

    /** A tuner that has honestly got as far as this state. */
    private FlywheelTuner reach(State s) {
        lower = new FlywheelSim(6000, 0.15, 0.12);   // light wheel, so it needs trimming
        FlywheelTuner t = tuner(LOWER_TARGET, Double.NaN);
        run(t, s);
        assertEquals(s, t.state());
        return t;
    }
}
