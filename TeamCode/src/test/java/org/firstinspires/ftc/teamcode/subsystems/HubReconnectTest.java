package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.Test;

/** After a hub drops out, the last command is sent once more. */
public class HubReconnectTest {
    @Test public void motorAndServoSendTheSameValueAgainOnce() {
        FakeDevice motor = new FakeDevice();
        FakeDevice servo = new FakeDevice();
        LiveMotor liveMotor = new LiveMotor(motor.as(DcMotorEx.class));
        LiveServo liveServo = new LiveServo(servo.as(Servo.class));
        for (int i = 0; i < 3; i++) {
            liveMotor.setPower(0.0);
            liveServo.set(0.4);
        }
        assertEquals(1, motor.count("setPower"));
        assertEquals(1, servo.count("setPosition"));
        HubReconnect.sendEverythingAgain();
        for (int i = 0; i < 3; i++) {
            liveMotor.setPower(0.0);
            liveServo.set(0.4);
        }
        assertEquals(2, motor.count("setPower"));
        assertEquals(2, servo.count("setPosition"));
    }

    @Test public void aServoIgnoresNaN() {
        FakeDevice servo = new FakeDevice();
        new LiveServo(servo.as(Servo.class)).set(Double.NaN);
        assertEquals(0, servo.count("setPosition"));
    }

    @Test public void flywheelsSendTheirPidfAndStateAgain() {
        FakeDevice motor = new FakeDevice();
        Flywheels wheels = new Flywheels(motor.as(DcMotorEx.class), null);
        wheels.start(0.0);
        wheels.update(0.01);
        int pidf = motor.count("setPIDFCoefficients");
        int power = motor.count("setPower");
        wheels.update(0.02);
        assertEquals("nothing is sent twice", power, motor.count("setPower"));
        HubReconnect.sendEverythingAgain();
        wheels.update(0.03);
        assertEquals(pidf + 1, motor.count("setPIDFCoefficients"));
        assertEquals(power + 1, motor.count("setPower"));
        assertEquals("setPower 1.0", motor.last("setPower"));
        wheels.update(0.04);
        assertEquals(power + 1, motor.count("setPower"));
    }

    @Test public void aStopIsSentExactlyOnceMore() {
        FakeDevice motor = new FakeDevice();
        LiveMotor live = new LiveMotor(motor.as(DcMotorEx.class));
        live.setPower(1.0, 0.0);
        live.setPower(0.0, 0.1);
        live.setPower(0.0, 0.5);
        assertEquals(2, motor.count("setPower"));
        for (double t = 0.8; t < 3.0; t += 0.1) live.setPower(0.0, t);
        assertEquals(3, motor.count("setPower"));
        assertEquals("setPower 0.0", motor.last("setPower"));
    }

    @Test public void aFlywheelStopIsSentExactlyOnceMore() {
        FakeDevice motor = new FakeDevice();
        Flywheels wheels = new Flywheels(motor.as(DcMotorEx.class), null);
        wheels.start(0.0);
        wheels.stop();
        int power = motor.count("setPower");
        for (double t = 0.1; t < 3.0; t += 0.1) wheels.update(t);
        assertEquals(power + 1, motor.count("setPower"));
        assertEquals("setPower 0.0", motor.last("setPower"));
    }
}
