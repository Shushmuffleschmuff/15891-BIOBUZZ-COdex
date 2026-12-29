package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelControl.State;
import org.junit.After;
import org.junit.Test;

/** Both motors share one power, worked out from the lower motor's encoder. */
public class FlywheelsTest {
    private final double lowerRpm = Config.Flywheel.LOWER_RPM;
    private final double p = Config.Flywheel.LOWER_P;
    private final double i = Config.Flywheel.LOWER_I;
    private final double d = Config.Flywheel.LOWER_D;
    private final double f = Config.Flywheel.LOWER_F;
    private final double below = Config.Flywheel.FULL_POWER_BELOW_RPM;

    private final FakeDevice lower = new FakeDevice();
    private final FakeDevice upper = new FakeDevice();
    private final Flywheels flywheels = new Flywheels(lower.as(DcMotorEx.class), upper.as(DcMotorEx.class));

    @After public void restoreConfig() {
        Config.Flywheel.LOWER_RPM = lowerRpm;
        Config.Flywheel.LOWER_P = p;
        Config.Flywheel.LOWER_I = i;
        Config.Flywheel.LOWER_D = d;
        Config.Flywheel.LOWER_F = f;
        Config.Flywheel.FULL_POWER_BELOW_RPM = below;
    }

    private static double ticks(double rpm) { return rpm * 28.0 / 60.0; }

    private static double power(FakeDevice motor) {
        return Double.parseDouble(motor.last("setPower").split(" ")[1]);
    }

    private static void gains(double p, double i, double d, double f) {
        Config.Flywheel.LOWER_P = p;
        Config.Flywheel.LOWER_I = i;
        Config.Flywheel.LOWER_D = d;
        Config.Flywheel.LOWER_F = f;
    }

    @Test public void startsOffAndCoasting() {
        assertFalse(flywheels.isOn());
        assertEquals("setZeroPowerBehavior FLOAT", lower.last("setZeroPowerBehavior"));
        assertEquals("setZeroPowerBehavior FLOAT", upper.last("setZeroPowerBehavior"));
        assertEquals("setMode RUN_WITHOUT_ENCODER", lower.last("setMode"));
        assertEquals("setMode RUN_WITHOUT_ENCODER", upper.last("setMode"));
        assertEquals(State.OFF, flywheels.lowerState());
    }

    @Test public void fullPowerThenHoldsWithTheHubFormula() {
        gains(45, 0, 0, 13);
        Config.Flywheel.LOWER_RPM = 3000; // 1400 ticks per second
        flywheels.start();
        flywheels.update(0.0);
        assertEquals(State.FULL_POWER, flywheels.lowerState());
        assertEquals(1.0, power(lower), 0);
        assertEquals(1.0, power(upper), 0);

        lower.velocity = ticks(2940); // 28 ticks per second too slow
        flywheels.update(0.01);
        assertEquals(State.HOLDING, flywheels.lowerState());
        assertEquals((13 * 1400 + 45 * 28) / 32767.0, power(lower), 1e-6);
        assertEquals(power(lower), power(upper), 0);
    }

    @Test public void aSmallErrorNeverSwingsThePower() {
        lower.velocity = ticks(lowerRpm);
        flywheels.start();
        flywheels.update(0.0);
        double hold = power(lower);
        assertTrue("" + hold, hold > 0.3 && hold < 0.9);
        for (int n = 1; n < 50; n++) { // the reading jumps one step of 43 RPM each way
            lower.velocity = ticks(lowerRpm) + (n % 2 == 0 ? 20 : -20);
            flywheels.update(n * 0.01);
            assertEquals(hold, power(lower), 0.05);
        }
    }

    @Test public void iFixesAWrongFAndIsKeptDuringFullPower() {
        gains(45, 1.2, 0, 13);
        lower.velocity = ticks(lowerRpm - 60);
        flywheels.start();
        flywheels.update(0.0);
        double before = power(lower);
        for (int n = 1; n <= 50; n++) flywheels.update(n * 0.01);
        double after = power(lower);
        assertTrue(before + " to " + after, after > before + 0.03);

        lower.velocity = ticks(lowerRpm - 500); // a shot
        flywheels.update(0.51);
        assertEquals(1.0, power(lower), 0);
        lower.velocity = ticks(lowerRpm - 60);
        flywheels.update(0.70);
        assertEquals(after, power(lower), 0.01);

        flywheels.stop();
        flywheels.start();
        flywheels.update(1.0);
        assertEquals(before, power(lower), 1e-6);
    }

    @Test public void neverBrakesAndNeverGoesOverFull() {
        lower.velocity = ticks(lowerRpm);
        flywheels.start();
        flywheels.update(0.0);
        Config.Flywheel.LOWER_RPM = 500;
        flywheels.update(0.01);
        assertEquals(State.HOLDING, flywheels.lowerState());
        assertEquals(0.0, power(lower), 0);

        Config.Flywheel.FULL_POWER_BELOW_RPM = 0;
        Config.Flywheel.LOWER_RPM = 20000;
        flywheels.update(0.02);
        assertEquals(1.0, power(lower), 0);
    }

    @Test public void aBadSettingGivesNoPower() {
        lower.velocity = ticks(lowerRpm);
        flywheels.start();
        Config.Flywheel.LOWER_F = Double.NaN;
        flywheels.update(0.0);
        assertEquals(0.0, power(lower), 0);
    }

    @Test public void unchangedPowerIsSentOnce() {
        flywheels.start();
        for (int n = 0; n < 50; n++) flywheels.update(n * 0.01);
        assertEquals(1, lower.count("setPower"));
        assertEquals(1, upper.count("setPower"));
        assertEquals(50, lower.velocityReads);
        assertEquals(0, upper.velocityReads);
    }

    @Test public void stopIsAlwaysSentToBoth() {
        flywheels.toggle();
        flywheels.update(0.0);
        flywheels.toggle();
        assertFalse(flywheels.isOn());
        assertEquals(0.0, power(lower), 0);
        assertEquals(0.0, power(upper), 0);
        int before = lower.count("setPower");
        flywheels.stop();
        assertEquals(before + 1, lower.count("setPower"));
        assertEquals(State.OFF, flywheels.lowerState());
    }

    @Test public void atSpeedOnlyWhenOnAndClose() {
        lower.velocity = ticks(lowerRpm);
        flywheels.update(0.0);
        assertFalse(flywheels.atSpeed());
        flywheels.start();
        flywheels.update(0.01);
        assertTrue(flywheels.atSpeed());
        assertEquals(lowerRpm, flywheels.lowerRpm(), 0.01);
        lower.velocity = ticks(lowerRpm - 200);
        flywheels.update(0.02);
        assertFalse(flywheels.atSpeed());
    }

    @Test public void noEncoderReadingStopsBothUntilSwitchedOffAndOn() {
        flywheels.start();
        flywheels.update(0.0);
        flywheels.update(1.1);
        assertEquals(State.FAULT, flywheels.lowerState());
        assertEquals(0.0, power(lower), 0);
        assertEquals(0.0, power(upper), 0);
        assertEquals("LOWER SHOOTER NOT TURNING", flywheels.fault());
        flywheels.stop();
        assertEquals("", flywheels.fault());
        flywheels.start();
        flywheels.update(2.0);
        assertEquals(1.0, power(lower), 0);
    }

    @Test public void aMissingMotorIsReportedAndNothingRuns() {
        Flywheels single = new Flywheels(lower.as(DcMotorEx.class), null);
        single.start();
        single.update(0.0);
        assertFalse(single.isAvailable());
        assertFalse(single.atSpeed());
        assertEquals(0.0, power(lower), 0);
        assertEquals("UPPER SHOOTER NOT FOUND", single.fault());

        Flywheels none = new Flywheels((DcMotorEx) null, null);
        none.toggle();
        none.update();
        none.stop();
        assertEquals("LOWER SHOOTER NOT FOUND", none.fault());
    }

    /** Different motors and wheels, a 50 ms old stepped reading, slow loops, and a sagging battery. */
    @Test public void holdsASteadySpeedOnManyWheels() {
        double[][] gains = {{p, i, d, f}, {47, 2.4, 0, 12.5}, {94, 0, 0, 12.5}}; // ours, then like the auto-tune's
        for (double[] g : gains) {
            gains(g[0], g[1], g[2], g[3]);
            for (double free : new double[] {5300, 6000}) {
                for (double heavy : new double[] {0.5, 1.0, 2.0}) {
                    for (double loop : new double[] {0.01, 0.02}) {
                        holds(free, heavy, loop, 1.0);
                        if (g[1] > 0) holds(free, heavy, loop, 0.9);
                    }
                }
            }
        }
    }

    private void holds(double freeRpm, double heavyS, double loopS, double battery) {
        FakeDevice motor = new FakeDevice();
        Flywheels wheels = new Flywheels(motor.as(DcMotorEx.class), new FakeDevice().as(DcMotorEx.class));
        double[] pastTicks = new double[50]; // one per millisecond
        double rpm = 0, position = 0, lastPower = 0, moved = 0;
        int loopMs = (int) Math.round(loopS * 1000), counted = 0;
        wheels.start();
        for (int ms = 0; ms < 9000; ms++) {
            double old = pastTicks[ms % 50];
            pastTicks[ms % 50] = Math.floor(position);
            motor.velocity = (Math.floor(position) - old) / 0.05;
            if (ms % loopMs == 0) {
                wheels.update(ms / 1000.0);
                if (ms > 7000) {
                    moved += Math.abs(power(motor) - lastPower);
                    counted++;
                }
                lastPower = power(motor);
            }
            double volts = ms < 5000 ? 1.0 : battery;
            rpm += ((lastPower * volts - 0.06) * freeRpm - rpm) * 0.001 / heavyS;
            rpm = Math.max(0, rpm);
            position += rpm * 28 / 60 * 0.001;
            if (ms > 7000) {
                String wheel = freeRpm + " RPM, " + heavyS + " s, loop " + loopS + ", battery " + battery;
                assertEquals(wheel, Config.Flywheel.LOWER_RPM, rpm, 100);
            }
        }
        assertTrue("power jumps " + moved / counted, moved / counted < 0.05);
        assertEquals(State.HOLDING, wheels.lowerState());
    }

    @Test public void atSpeedLimits() {
        assertTrue(FlywheelMath.atSpeed(3350, 3500, 150));
        assertTrue(FlywheelMath.atSpeed(3650, 3500, 150));
        assertFalse(FlywheelMath.atSpeed(3349, 3500, 150));
        assertFalse(FlywheelMath.atSpeed(3651, 3500, 150));
    }
}
