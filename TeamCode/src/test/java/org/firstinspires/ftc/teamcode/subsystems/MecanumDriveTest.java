package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.junit.Before;
import org.junit.Test;

public class MecanumDriveTest {
    /** Order: front left, front right, back left, back right. */
    private final FakeDevice[] wheels = new FakeDevice[4];
    private MecanumDrive drive;

    @Before public void create() {
        DcMotor[] motors = new DcMotor[4];
        for (int i = 0; i < 4; i++) {
            wheels[i] = new FakeDevice();
            motors[i] = wheels[i].as(DcMotor.class);
        }
        drive = new MecanumDrive(motors[0], motors[1], motors[2], motors[3]);
    }

    private static void check(double strafe, double forward, double turn, double... expected) {
        assertArrayEquals(expected, MecanumMath.mix(strafe, forward, turn), 1e-9);
    }

    @Test public void mixing() {
        check(0, 1, 0, 1, 1, 1, 1);
        check(1, 0, 0, 1, -1, -1, 1);
        check(0, 0, 1, 1, -1, 1, -1);
        check(0.1, 0.3, 0.2, 0.6, 0.0, 0.4, 0.2);
        check(1, 1, 1, 1, -1.0 / 3, 1.0 / 3, 1.0 / 3);
    }

    @Test public void fullForwardIsFullPowerOnTheFirstCall() {
        drive.drive(0, 1, 0);
        for (FakeDevice wheel : wheels) {
            assertEquals("setPower 1.0", wheel.last("setPower"));
            assertEquals("setMode RUN_WITHOUT_ENCODER", wheel.last("setMode"));
            assertEquals("setZeroPowerBehavior FLOAT", wheel.last("setZeroPowerBehavior"));
        }
    }

    @Test public void motorDirections() {
        assertEquals("setDirection REVERSE", wheels[0].last("setDirection"));
        assertEquals("setDirection FORWARD", wheels[1].last("setDirection"));
        assertEquals("setDirection REVERSE", wheels[2].last("setDirection"));
        assertEquals("setDirection FORWARD", wheels[3].last("setDirection"));
    }

    @Test public void heldStickWritesOnceAndStopIsNeverSkipped() {
        for (int i = 0; i < 50; i++) drive.drive(0, 0.5, 0);
        assertEquals(2, wheels[0].count("setPower")); // the stop at the start, then one drive
        for (int i = 0; i < 50; i++) drive.drive(0, 0, 0);
        assertEquals(3, wheels[0].count("setPower"));
        drive.stop();
        drive.stop();
        for (FakeDevice wheel : wheels) assertEquals(5, wheel.count("setPower"));
    }
}
