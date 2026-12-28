package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Config;
import org.junit.After;
import org.junit.Test;

import java.util.HashMap;
import java.util.Map;

public class MechanismsTest {
    private final double hood = Config.Servos.HOOD;
    private final double gateOpen = Config.Servos.GATE_OPEN;
    private final FakeDevice a = new FakeDevice();
    private final FakeDevice b = new FakeDevice();

    @After public void restoreConfig() {
        Config.Servos.HOOD = hood;
        Config.Servos.GATE_OPEN = gateOpen;
    }

    @Test public void newNameFirstThenOldThenNull() {
        final Map<String, String> devices = new HashMap<>();
        Hardware.Lookup<String> lookup = new Hardware.Lookup<String>() {
            @Override public String get(String name) { return devices.get(name); }
        };
        assertNull(Hardware.firstFound(lookup, "intake", "in"));
        devices.put("in", "old");
        assertEquals("old", Hardware.firstFound(lookup, "intake", "in"));
        devices.put("intake", "new");
        assertEquals("new", Hardware.firstFound(lookup, "intake", "in"));
    }

    @Test public void smallPowerChangesAreSkippedButStartAndStopAreNot() {
        LiveMotor motor = new LiveMotor(a.as(DcMotor.class));
        motor.setPower(0.500);
        motor.setPower(0.500);
        motor.setPower(0.504);
        assertEquals(1, a.count("setPower"));
        motor.setPower(0.506);
        assertEquals("setPower 0.506", a.last("setPower"));
        motor.setPower(0.001);
        motor.setPower(0.0);
        assertEquals("setPower 0.0", a.last("setPower"));
        motor.setPower(0.001);
        assertEquals("setPower 0.001", a.last("setPower"));
        assertEquals(5, a.count("setPower"));
        motor.stop();
        motor.stop();
        assertEquals(7, a.count("setPower"));
    }

    @Test public void flowerBarKeepsTheWorkingPositions() {
        FlowerBar bar = new FlowerBar(a.as(Servo.class), b.as(Servo.class));
        assertFalse(bar.isDown());
        assertEquals("setPosition 0.75", a.last("setPosition"));
        assertEquals("setPosition 0.34", b.last("setPosition"));
        bar.toggle();
        bar.update();
        assertTrue(bar.isDown());
        assertEquals("setPosition 0.0", a.last("setPosition"));
        assertEquals("setPosition 0.76", b.last("setPosition"));
        assertEquals(2, a.count("setPosition"));
        bar.toggle();
        assertEquals("setPosition 0.75", a.last("setPosition"));
    }

    @Test public void intakeKeepsDirectionAndPower() {
        Intake intake = new Intake(a.as(DcMotor.class));
        assertEquals("setDirection REVERSE", a.last("setDirection"));
        intake.in();
        intake.in();
        assertEquals("setPower 0.9", a.last("setPower"));
        assertEquals(2, a.count("setPower")); // the stop at the start, then one in()
        intake.out();
        assertEquals("setPower -0.9", a.last("setPower"));
        intake.stop();
        assertEquals("setPower 0.0", a.last("setPower"));
    }

    @Test public void gateMovesParksSorterAndFollowsLiveValue() {
        Gate gate = new Gate(a.as(Servo.class), b.as(Servo.class));
        assertFalse(gate.isOpen());
        assertEquals("setPosition 0.5", a.last("setPosition"));
        gate.toggle();
        assertTrue(gate.isOpen());
        assertEquals("setPosition 1.0", a.last("setPosition"));
        Config.Servos.GATE_OPEN = 0.8;
        gate.update();
        gate.update();
        assertEquals("setPosition 0.8", a.last("setPosition"));
        assertEquals(3, a.count("setPosition"));
        assertEquals("setPosition 0.675", b.last("setPosition"));
        assertEquals(1, b.count("setPosition"));
    }

    @Test public void hoodIsMirroredLiveAndClamped() {
        Hood h = new Hood(a.as(Servo.class), b.as(Servo.class));
        assertEquals("setDirection FORWARD", a.last("setDirection"));
        assertEquals("setDirection REVERSE", b.last("setDirection"));
        assertEquals("setPosition " + hood, a.last("setPosition"));
        h.update();
        assertEquals(1, a.count("setPosition"));
        Config.Servos.HOOD = 5.0;
        h.update();
        assertEquals("setPosition " + Config.Servos.HOOD_MAX, a.last("setPosition"));
        assertEquals("setPosition " + Config.Servos.HOOD_MAX, b.last("setPosition"));
        Config.Servos.HOOD = -5.0;
        assertEquals(Config.Servos.HOOD_MIN, h.position(), 0.0);
    }

    @Test public void missingHardwareDoesNothing() {
        Intake intake = new Intake((DcMotor) null);
        intake.in();
        intake.stop();
        assertFalse(intake.isAvailable());
        Gate gate = new Gate(null, null);
        gate.open();
        gate.update();
        assertFalse(gate.isAvailable());
        Hood h = new Hood(a.as(Servo.class), null);
        h.update();
        assertFalse(h.isAvailable());
        FlowerBar bar = new FlowerBar(null, a.as(Servo.class));
        bar.toggle();
        assertFalse(bar.isAvailable());
        assertTrue(a.writes.isEmpty());
        MecanumDrive drive = new MecanumDrive(null, null, null, null);
        drive.drive(0, 1, 0);
        drive.stop();
        assertFalse(drive.isAvailable());
    }
}
