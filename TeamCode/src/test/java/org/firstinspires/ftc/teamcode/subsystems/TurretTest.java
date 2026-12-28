package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.Before;
import org.junit.Test;

/** Turret with a fake motor. Numbers are written out, not read from Config, so a wrong Config fails. */
public class TurretTest {
    private FakeDevice motor;
    private Turret turret;

    @Before public void setUp() {
        Turret.forgetZero();
        motor = new FakeDevice();
        motor.position = 1000;
        turret = new Turret(motor.as(DcMotorEx.class));
    }

    private void aimFromRedCorner() {
        turret.aimAt(-62.874, -61.754, 0.0, 0, 0, 0, -12.75, -9.264);
    }

    @Test public void oneTurretTurnIs2150Point8Ticks() {
        motor.position = 1000 + 538; // a quarter turn of 2150.8
        turret.readAngleOnly();
        assertEquals(90.0, turret.angleDeg(), 0.1);
    }

    @Test public void fromTheRedCornerItTurnsLeftToTheGoal() throws InterruptedException {
        aimFromRedCorner();
        assertEquals(46.3, turret.targetDeg(), 0.2);
        turret.update();
        Thread.sleep(5);
        turret.update();
        assertTrue(Double.parseDouble(motor.last("setPower").split(" ")[1]) > 0.0);
    }

    @Test public void theAimIsKeptWhenThereIsNoPositionAfterwards() {
        aimFromRedCorner();
        turret.hold();
        assertEquals(46.3, turret.targetDeg(), 0.2);
    }

    @Test public void nudgeMovesTheAimWhileAimingAndWhileHoldingUntilReset() {
        turret.nudge(2.0); // holding at 0
        assertEquals(2.0, turret.targetDeg(), 1e-6);
        aimFromRedCorner();
        assertEquals(48.3, turret.targetDeg(), 0.2);
        turret.nudge(-4.0);
        aimFromRedCorner();
        assertEquals(44.3, turret.targetDeg(), 0.2);
        turret.resetController();
        aimFromRedCorner();
        assertEquals(46.3, turret.targetDeg(), 0.2);
    }

    @Test public void restartingTheOpModeKeepsTheZeroAndDoesNotMove() {
        motor.position = 1000 + 538;
        Turret second = new Turret(motor.as(DcMotorEx.class));
        assertEquals(90.0, second.angleDeg(), 0.1);
        assertEquals("stays where it is", 90.0, second.targetDeg(), 0.1);
        second.zeroHere();
        assertEquals(0.0, second.angleDeg(), 1e-6);
    }

    @Test public void missingMotorDoesNothing() {
        Turret none = new Turret((DcMotorEx) null);
        none.nudge(2.0);
        none.update();
        none.resetController();
        none.stop();
    }

    @Test public void aimAngleLeavesOutTheNudgeSoABackupLockDoesNotAddItTwice() {
        aimFromRedCorner();
        turret.nudge(2.0);
        double before = turret.aimDeg();
        turret.aimAtAngle(turret.aimDeg(), 0.0);
        assertEquals(before, turret.aimDeg(), 1e-9);
        assertEquals(48.3, turret.targetDeg(), 0.2);
    }

    @Test public void aHubThatLostPowerDoesNotLoseTheAngle() {
        motor.position = 1000 + 538;
        turret.readAngleOnly();
        motor.position = 0; // the hub restarted and counts from 0 again
        HubReconnect.sendEverythingAgain();
        turret.readAngleOnly();
        assertEquals(90.0, turret.angleDeg(), 0.2);
        motor.position = 60; // and it still follows the turret afterwards
        turret.readAngleOnly();
        assertEquals(100.0, turret.angleDeg(), 0.3);
    }

    @Test public void aReconnectWithoutPowerLossKeepsTheRealAngle() {
        motor.position = 1000 + 538;
        HubReconnect.sendEverythingAgain();
        turret.readAngleOnly();
        assertEquals(90.0, turret.angleDeg(), 0.1);
    }
}
