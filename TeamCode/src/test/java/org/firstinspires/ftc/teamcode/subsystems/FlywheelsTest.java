package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelControl.State;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class FlywheelsTest {
    private final double lowerRpm = Config.Flywheel.LOWER_RPM;
    private final double upperRpm = Config.Flywheel.UPPER_RPM;
    private final double lowerP = Config.Flywheel.LOWER_P;
    private final double below = Config.Flywheel.FULL_POWER_BELOW_RPM;

    private final FakeDevice lower = new FakeDevice();
    private final FakeDevice upper = new FakeDevice();
    private Flywheels flywheels;

    @Before public void create() {
        flywheels = new Flywheels(lower.as(DcMotorEx.class), upper.as(DcMotorEx.class));
    }

    @After public void restoreConfig() {
        Config.Flywheel.LOWER_RPM = lowerRpm;
        Config.Flywheel.UPPER_RPM = upperRpm;
        Config.Flywheel.LOWER_P = lowerP;
        Config.Flywheel.FULL_POWER_BELOW_RPM = below;
    }

    private static double ticks(double rpm) { return rpm * 28.0 / 60.0; }

    /** On, both wheels at target, PIDF holding. */
    private void holdAtTarget() {
        lower.velocity = ticks(lowerRpm);
        upper.velocity = ticks(upperRpm);
        flywheels.start(0);
        flywheels.update(0.01);
        assertEquals(State.HOLDING, flywheels.lowerState());
        assertEquals(State.HOLDING, flywheels.upperState());
    }

    @Test public void startsOffAndCoasting() {
        assertFalse(flywheels.isOn());
        assertEquals("setZeroPowerBehavior FLOAT", lower.last("setZeroPowerBehavior"));
        assertEquals("setDirection REVERSE", lower.last("setDirection"));
        assertEquals("setDirection FORWARD", upper.last("setDirection"));
        assertEquals("setPower 0.0", lower.last("setPower"));
        assertEquals(0, lower.count("setVelocity"));
        assertEquals(1, lower.count("setPIDFCoefficients"));
    }

    @Test public void fullPowerThenPidfHolds() {
        flywheels.start(0);
        assertEquals(State.FULL_POWER, flywheels.lowerState());
        assertEquals("setMode RUN_WITHOUT_ENCODER", lower.last("setMode"));
        assertEquals("setPower 1.0", lower.last("setPower"));
        assertEquals(0, lower.count("setVelocity"));

        lower.velocity = ticks(lowerRpm - 50);
        upper.velocity = ticks(upperRpm - 500);
        flywheels.update(0.5);
        assertEquals(State.HOLDING, flywheels.lowerState());
        assertEquals("setMode RUN_USING_ENCODER", lower.last("setMode"));
        assertEquals("setVelocity " + ticks(lowerRpm), lower.last("setVelocity"));
        assertEquals(State.FULL_POWER, flywheels.upperState());

        upper.velocity = ticks(upperRpm);
        flywheels.update(0.6);
        assertEquals("setVelocity " + ticks(upperRpm), upper.last("setVelocity"));
    }

    @Test public void zeroTurnsFullPowerOff() {
        Config.Flywheel.FULL_POWER_BELOW_RPM = 0.0;
        flywheels.start(0);
        flywheels.update(0.01);
        assertEquals(State.HOLDING, flywheels.lowerState());
        assertEquals("setVelocity " + ticks(lowerRpm), lower.last("setVelocity"));
        assertEquals("setPower 0.0", lower.last("setPower"));
    }

    @Test public void unchangedValuesCauseNoWritesInAnyState() {
        int off = lower.writes.size();
        for (int i = 0; i < 50; i++) flywheels.update(i * 0.01);
        assertEquals(off, lower.writes.size());

        flywheels.start(0);
        int fullPower = lower.writes.size();
        for (int i = 0; i < 50; i++) flywheels.update(i * 0.01);
        assertEquals(State.FULL_POWER, flywheels.lowerState());
        assertEquals(fullPower, lower.writes.size());

        lower.velocity = ticks(lowerRpm);
        flywheels.update(0.6);
        int holding = lower.writes.size();
        for (int i = 0; i < 50; i++) {
            flywheels.start(0.6 + i * 0.01);
            flywheels.update(0.6 + i * 0.01);
        }
        assertEquals(State.HOLDING, flywheels.lowerState());
        assertEquals(holding, lower.writes.size());
    }

    @Test public void speedIsReadOncePerUpdate() {
        flywheels.start(0);
        assertEquals(0, lower.velocityReads);
        flywheels.update(0.01);
        flywheels.atSpeed();
        flywheels.lowerRpm();
        flywheels.upperRpm();
        flywheels.fault();
        assertEquals(1, lower.velocityReads);
        assertEquals(1, upper.velocityReads);
    }

    @Test public void rpmStepsNeverUseFullPowerOrRewritePidf() {
        holdAtTarget();
        int modes = lower.count("setMode");
        for (int i = 1; i <= 10; i++) { // ten quick presses, before the wheel speeds up at all
            Config.Flywheel.LOWER_RPM = lowerRpm + i * Config.Flywheel.RPM_STEP;
            Config.Flywheel.UPPER_RPM = upperRpm - i * Config.Flywheel.RPM_STEP;
            flywheels.update(i * 0.01);
            assertEquals("setVelocity " + ticks(lowerRpm + 20 * i), lower.last("setVelocity"));
            assertEquals("setVelocity " + ticks(upperRpm - 20 * i), upper.last("setVelocity"));
        }
        assertEquals(State.HOLDING, flywheels.lowerState());
        assertEquals(State.HOLDING, flywheels.upperState());
        assertEquals(modes, lower.count("setMode"));
        assertEquals(1, lower.count("setPIDFCoefficients"));
        assertEquals(1, upper.count("setPIDFCoefficients"));
    }

    @Test public void loweringTheTargetNeverBrakesOrReverses() {
        holdAtTarget();
        int powers = lower.count("setPower");
        int modes = lower.count("setMode");
        Config.Flywheel.LOWER_RPM = lowerRpm - 1000;
        flywheels.update(0.02);
        assertEquals(State.HOLDING, flywheels.lowerState());
        assertEquals("setVelocity " + ticks(lowerRpm - 1000), lower.last("setVelocity"));
        assertEquals(powers, lower.count("setPower"));
        assertEquals(modes, lower.count("setMode"));
    }

    @Test public void pidfChangeIsSentOnceToThatMotorOnly() {
        holdAtTarget();
        int velocities = lower.count("setVelocity");
        Config.Flywheel.LOWER_P += 1;
        flywheels.update(0.02);
        flywheels.update(0.03);
        assertEquals(2, lower.count("setPIDFCoefficients"));
        assertEquals(1, upper.count("setPIDFCoefficients"));
        assertEquals(velocities, lower.count("setVelocity"));
    }

    @Test public void stopCoastsFromHoldingAndCanStartAgain() {
        holdAtTarget();
        int velocities = lower.count("setVelocity");
        flywheels.stop();
        assertFalse(flywheels.isOn());
        assertEquals(State.OFF, flywheels.lowerState());
        assertEquals("setMode RUN_WITHOUT_ENCODER", lower.last("setMode"));
        assertEquals("setPower 0.0", lower.writes.get(lower.writes.size() - 1));
        flywheels.start(1);
        assertEquals(velocities + 1, lower.count("setVelocity"));
        assertEquals("setMode RUN_USING_ENCODER", lower.last("setMode"));
    }

    @Test public void stopCoastsFromFullPower() {
        flywheels.toggle();
        assertEquals("setPower 1.0", lower.last("setPower"));
        flywheels.toggle();
        assertEquals("setPower 0.0", lower.last("setPower"));
        assertEquals("setMode RUN_WITHOUT_ENCODER", lower.last("setMode"));
    }

    @Test public void stopIsNeverSkipped() {
        int before = lower.count("setPower");
        flywheels.stop();
        flywheels.stop();
        assertEquals(before + 2, lower.count("setPower"));
    }

    @Test public void atSpeedNeedsBothWheelsAndOn() {
        lower.velocity = ticks(lowerRpm);
        upper.velocity = ticks(upperRpm);
        flywheels.update(0);
        assertFalse(flywheels.atSpeed());
        flywheels.start(0.01);
        assertTrue(flywheels.atSpeed());
        assertEquals(lowerRpm, flywheels.lowerRpm(), 0.01);
        upper.velocity = 0;
        flywheels.update(0.02);
        assertFalse(flywheels.atSpeed());
    }

    @Test public void faultedWheelStopsButDoesNotBlockTheOther() {
        lower.velocity = ticks(lowerRpm);
        flywheels.start(0);
        flywheels.update(0.5);
        assertFalse(flywheels.atSpeed());
        flywheels.update(1.1);
        assertEquals(State.FAULT, flywheels.upperState());
        assertEquals("setPower 0.0", upper.last("setPower"));
        assertTrue(flywheels.fault().startsWith("UPPER SHOOTER not turning"));
        assertEquals(State.HOLDING, flywheels.lowerState());
        assertTrue(flywheels.atSpeed());

        flywheels.stop();
        assertEquals("", flywheels.fault());
        flywheels.start(2);
        assertEquals(State.FULL_POWER, flywheels.upperState());
    }

    @Test public void bothFaultedIsNeverReady() {
        flywheels.start(0);
        flywheels.update(1.1);
        assertFalse(flywheels.atSpeed());
        assertTrue(flywheels.fault().contains("LOWER SHOOTER not turning"));
        assertTrue(flywheels.fault().contains("UPPER SHOOTER not turning"));
    }

    @Test public void oneMissingMotorIsReportedAndIgnored() {
        Flywheels single = new Flywheels(lower.as(DcMotorEx.class), null);
        lower.velocity = ticks(lowerRpm);
        single.start(0);
        single.update(0.01);
        assertTrue(single.isAvailable());
        assertTrue(single.atSpeed());
        assertEquals(0.0, single.upperRpm(), 0.0);
        assertEquals(State.OFF, single.upperState());
        assertEquals("UPPER SHOOTER NOT FOUND", single.fault());
    }

    @Test public void noMotorsNeverReadyAndNeverCrashes() {
        Flywheels none = new Flywheels((DcMotorEx) null, null);
        none.toggle();
        none.update();
        assertFalse(none.isAvailable());
        assertFalse(none.atSpeed());
        assertEquals(State.OFF, none.lowerState());
        assertEquals("LOWER SHOOTER NOT FOUND, UPPER SHOOTER NOT FOUND", none.fault());
        none.stop();
    }

    @Test public void atSpeedLimits() {
        assertTrue(FlywheelMath.atSpeed(3350, 3500, 150));
        assertTrue(FlywheelMath.atSpeed(3650, 3500, 150));
        assertFalse(FlywheelMath.atSpeed(3349, 3500, 150));
        assertFalse(FlywheelMath.atSpeed(3651, 3500, 150));
    }
}
