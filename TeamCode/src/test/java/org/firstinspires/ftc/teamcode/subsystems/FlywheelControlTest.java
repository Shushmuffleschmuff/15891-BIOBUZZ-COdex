package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelControl.State;
import org.junit.Test;

public class FlywheelControlTest {
    private static final double BELOW = Config.Flywheel.FULL_POWER_BELOW_RPM;
    private static final double ENDS = Config.Flywheel.FULL_POWER_ENDS_RPM;
    private static final double TARGET = 3500;

    private final FlywheelControl control = new FlywheelControl();

    private void check(State expected, double targetRpm, double rpm, double nowS) {
        assertEquals(expected, control.update(true, targetRpm, rpm, nowS, BELOW, ENDS));
        assertEquals(expected, control.state());
    }

    @Test public void switchPoints() {
        check(State.FULL_POWER, TARGET, 0, 0);
        check(State.FULL_POWER, TARGET, TARGET - ENDS - 1, 0.5);
        check(State.HOLDING, TARGET, TARGET - ENDS, 0.6);
        check(State.HOLDING, TARGET, TARGET - BELOW + 1, 0.7);
        check(State.FULL_POWER, TARGET, TARGET - BELOW, 0.8);
    }

    @Test public void noiseAtEitherSwitchPointDoesNotChatter() {
        for (double centre : new double[] {TARGET - ENDS, TARGET - BELOW}) {
            FlywheelControl noisy = new FlywheelControl();
            State last = noisy.update(true, TARGET, 0, 0, BELOW, ENDS);
            int changes = 0;
            for (int i = 1; i < 200; i++) {
                State now = noisy.update(true, TARGET, centre + (i % 2 == 0 ? 40 : -40),
                        i * 0.01, BELOW, ENDS);
                if (now != last) changes++;
                last = now;
            }
            assertTrue("changes " + changes, changes <= 1);
        }
    }

    @Test public void endsAtOrAboveBelowIsTreatedAsHalf() {
        control.update(true, TARGET, 0, 0, 300, 500);
        assertEquals(State.FULL_POWER, control.update(true, TARGET, TARGET - 151, 0.5, 300, 500));
        assertEquals(State.HOLDING, control.update(true, TARGET, TARGET - 150, 0.6, 300, 500));
        assertEquals(State.HOLDING, control.update(true, TARGET, TARGET - 299, 0.7, 300, 500));
    }

    @Test public void zeroDisablesFullPowerEvenWhileInIt() {
        assertEquals(State.HOLDING, control.update(true, TARGET, 0, 0, 0, ENDS));
        check(State.FULL_POWER, TARGET, 0, 0.1);
        assertEquals(State.HOLDING, control.update(true, TARGET, 0, 0.2, 0, ENDS));
    }

    @Test public void givesUpAfterFourSecondsUntilTheTargetChanges() {
        check(State.FULL_POWER, TARGET, 0, 0);
        check(State.FULL_POWER, TARGET, 3000, 3.9);
        check(State.HOLDING, TARGET, 3000, 4.1);
        check(State.HOLDING, TARGET, 3000, 20);
        check(State.FULL_POWER, TARGET + 20, 3000, 21);
    }

    @Test public void givesUpAfterFourSecondsUntilSwitchedOffAndOn() {
        check(State.FULL_POWER, TARGET, 0, 0);
        check(State.HOLDING, TARGET, 3000, 4.1);
        assertEquals(State.OFF, control.update(false, TARGET, 3000, 5, BELOW, ENDS));
        check(State.FULL_POWER, TARGET, 3000, 6);
    }

    @Test public void deadEncoderFaultsUntilSwitchedOffAndOn() {
        check(State.FULL_POWER, TARGET, 0, 0);
        check(State.FULL_POWER, TARGET, 0, 0.9);
        check(State.FAULT, TARGET, 0, 1.1);
        check(State.FAULT, TARGET + 500, 3000, 2);
        assertEquals(State.OFF, control.update(false, TARGET, 0, 3, BELOW, ENDS));
        check(State.FULL_POWER, TARGET, 0, 4);
    }

    @Test public void reversedEncoderFaults() {
        check(State.FULL_POWER, TARGET, 0, 0);
        check(State.FULL_POWER, TARGET, -2000, 0.9);
        check(State.FAULT, TARGET, -3000, 1.1);
    }

    @Test public void loweringTheTargetHolds() {
        check(State.HOLDING, TARGET, TARGET, 0);
        check(State.HOLDING, TARGET - 1000, TARGET, 0.1);
    }

    // ---- Simulated wheel ----

    /**
     * A flywheel with inertia, a velocity reading 50 ms old, and the hub's PIDF in its own units
     * (32767 = full power). A model for comparing controllers, not a measurement of our robot.
     */
    private static final class SimWheel {
        static final double DT = 0.01;
        static final double FREE_RPM = 5600;
        static final double TIME_CONSTANT_S = 1.2;

        final FlywheelControl control = new FlywheelControl();
        final double[] past = new double[5];
        final double belowRpm;
        double rpm;
        double peakRpm;
        double nowS;
        double integral;
        double lastError;
        int fullPowerStarts;

        SimWheel(double belowRpm) { this.belowRpm = belowRpm; }

        void step(double target) {
            double seen = past[0];
            System.arraycopy(past, 1, past, 0, past.length - 1);
            past[past.length - 1] = rpm;

            State before = control.state();
            State state = control.update(true, target, seen, nowS, belowRpm, ENDS);
            if (state == State.FULL_POWER && before != state) fullPowerStarts++;
            if (state == State.HOLDING && before != state) {
                integral = 0;
                lastError = FlywheelMath.rpmToTicksPerS(target - seen);
            }
            double power = state == State.FULL_POWER ? 1.0 : pidf(target, seen);
            rpm += (power * FREE_RPM - rpm) / TIME_CONSTANT_S * DT;
            peakRpm = Math.max(peakRpm, rpm);
            nowS += DT;
        }

        private double pidf(double target, double seen) {
            double error = FlywheelMath.rpmToTicksPerS(target - seen);
            double raw = Config.Flywheel.LOWER_P * error
                    + Config.Flywheel.LOWER_I * integral
                    + Config.Flywheel.LOWER_D * (error - lastError)
                    + Config.Flywheel.LOWER_F * FlywheelMath.rpmToTicksPerS(target);
            lastError = error;
            if (Math.abs(raw) < 32767) integral += error;
            return Math.max(-1, Math.min(1, raw / 32767));
        }

        /** Seconds until the wheel itself, not the late reading, is within READY_WITHIN_RPM. */
        double secondsToReady(double target) {
            double readyS = Double.NaN;
            for (int i = 0; i < 500; i++) {
                step(target);
                if (Double.isNaN(readyS)
                        && FlywheelMath.atSpeed(rpm, target, Config.Flywheel.READY_WITHIN_RPM)) {
                    readyS = nowS;
                }
            }
            return readyS;
        }
    }

    @Test public void fullPowerIsFasterThanPidfAlone() {
        for (double target : new double[] {Config.Flywheel.LOWER_RPM, Config.Flywheel.UPPER_RPM}) {
            SimWheel bangBang = new SimWheel(BELOW);
            SimWheel pidfOnly = new SimWheel(0);
            double bangBangS = bangBang.secondsToReady(target);
            double pidfOnlyS = pidfOnly.secondsToReady(target);
            String result = String.format("SIM %.0f RPM: full power first %.2f s, overshoot %.0f"
                            + " RPM; PIDF alone %.2f s, overshoot %.0f RPM",
                    target, bangBangS, bangBang.peakRpm - target,
                    pidfOnlyS, pidfOnly.peakRpm - target);
            System.out.println(result);
            assertTrue(result, bangBangS < pidfOnlyS);
            assertEquals(result, 1, bangBang.fullPowerStarts);
            assertTrue(result, bangBang.peakRpm - target < Config.Flywheel.READY_WITHIN_RPM);
            assertEquals(result, target, bangBang.rpm, Config.Flywheel.READY_WITHIN_RPM);
        }
    }

    @Test public void volleyUsesFullPowerAtMostOncePerShot() {
        SimWheel wheel = new SimWheel(BELOW);
        wheel.secondsToReady(TARGET);
        int before = wheel.fullPowerStarts;
        for (int shot = 0; shot < 5; shot++) {
            wheel.rpm -= 450;
            for (int i = 0; i < 50; i++) wheel.step(TARGET);
        }
        assertEquals(before + 5, wheel.fullPowerStarts);

        before = wheel.fullPowerStarts;
        for (int shot = 0; shot < 5; shot++) { // small dips are left to the PIDF
            wheel.rpm -= 150;
            for (int i = 0; i < 50; i++) wheel.step(TARGET);
        }
        assertEquals(before, wheel.fullPowerStarts);
    }

    @Test public void fullPowerComesBackOnceTheWheelReachesTargetAfterGivingUp() {
        FlywheelControl c = new FlywheelControl();
        c.update(true, 3500, 0, 0.0, 300, 100);
        c.update(true, 3500, 2000, 4.1, 300, 100);
        assertEquals(FlywheelControl.State.HOLDING, c.update(true, 3500, 2500, 4.2, 300, 100));
        c.update(true, 3500, 3480, 6.0, 300, 100);
        assertEquals(FlywheelControl.State.FULL_POWER, c.update(true, 3500, 3000, 6.1, 300, 100));
    }
}
