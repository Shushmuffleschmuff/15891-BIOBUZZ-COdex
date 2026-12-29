package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.aim.AimMath;
import org.firstinspires.ftc.teamcode.config.Config;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class TurretPidTest {
    private static final double DT = 0.01;
    private static final double FREE_SPEED = 468.0; // deg/s at full power: 312 RPM / 4 * 6

    private final TurretPid pid = new TurretPid();
    private double now = 0;
    // Simple motor model: speed heads for power * FREE_SPEED with a lag.
    private double angle = 0;
    private double speed = 0;
    private double lag = 0.08;
    private double wiring = 1; // -1 = motor plugged in backwards
    private double maxPowerSeen = 0;
    private double friction = 0; // power needed to get it moving
    private double pull = 0;     // a wire pulling on it, as motor power

    private double[] saved;

    @Before public void saveConfig() {
        saved = new double[] {Config.Turret.P, Config.Turret.I, Config.Turret.D, Config.Turret.TURN_FEEDFORWARD,
                Config.Turret.MAX_POWER, Config.Turret.MIN_DEG, Config.Turret.MAX_DEG};
        Config.Turret.P = 0.035;
        Config.Turret.I = 0.0;
        Config.Turret.D = 0.003;
        Config.Turret.TURN_FEEDFORWARD = 0.0021;
        Config.Turret.MAX_POWER = 0.80;
        Config.Turret.MIN_DEG = -180;
        Config.Turret.MAX_DEG = 180;
    }

    @After public void restoreConfig() {
        Config.Turret.P = saved[0];
        Config.Turret.I = saved[1];
        Config.Turret.D = saved[2];
        Config.Turret.TURN_FEEDFORWARD = saved[3];
        Config.Turret.MAX_POWER = saved[4];
        Config.Turret.MIN_DEG = saved[5];
        Config.Turret.MAX_DEG = saved[6];
    }

    /** One loop. The encoder is rounded to whole ticks like the real one. */
    private double step() {
        now += DT;
        double ticks = Math.rint(angle * Config.Turret.TICKS_PER_DEGREE);
        double power = pid.update(ticks / Config.Turret.TICKS_PER_DEGREE, now);
        double push = wiring * power + pull;
        if (friction > 0 && Math.abs(speed) < 2 && Math.abs(push) < friction) {
            speed = 0;
        } else {
            double way = Math.signum(Math.abs(speed) >= 2 ? speed : push);
            speed += ((push - 0.7 * friction * way) * FREE_SPEED - speed) * DT / lag;
        }
        angle += speed * DT;
        maxPowerSeen = Math.max(maxPowerSeen, Math.abs(power));
        return power;
    }

    private void run(double seconds, double wanted, double rate) {
        for (int i = 0; i < seconds / DT; i++) {
            pid.aimAt(wanted, rate, now);
            step();
        }
    }

    @Test public void convergesAndStays() {
        run(2, 90, 0);
        for (int i = 0; i < 100; i++) {
            run(DT, 90, 0);
            assertEquals(90, angle, 1.0);
        }
        assertTrue(pid.onTarget(angle));
        assertEquals("", pid.fault());
        assertTrue(maxPowerSeen <= 0.80 + 1e-9);
    }

    @Test public void turnsNinetyDegreesInAboutHalfASecond() {
        run(0.6, 90, 0);
        assertTrue("at " + angle, pid.onTarget(angle));
    }

    @Test public void tracksWhileTheRobotDrivesAndTurns() {
        double x = -50, y = -50, heading = 0;
        double tx = -12.75, ty = -9.264;
        for (int i = 0; i < 800; i++) {
            double t = i * DT;
            double omega = 1.5 * Math.sin(1.5 * t); // up to 86 deg/s each way
            double vx = 10 * Math.cos(t), vy = 10 * Math.sin(t);
            x += vx * DT;
            y += vy * DT;
            heading += omega * DT;
            pid.aimAt(AimMath.angleToTargetDeg(x, y, heading, tx, ty),
                    AimMath.targetRateDegPerS(x, y, vx, vy, omega, tx, ty), now);
            step();
            if (t > 1.5) {
                double miss = AimMath.wrapDeg(AimMath.angleToTargetDeg(x, y, heading, tx, ty) - angle);
                assertEquals("at " + t, 0, miss, 5.0);
            }
        }
        assertEquals("", pid.fault());
    }

    @Test public void feedforwardRunsInsideTheTolerance() {
        pid.aimAt(0.2, 50, now);
        pid.update(0, now);
        now += DT;
        // 0.0021 * 50 plus D * (50 - 0)
        assertEquals(0.105 + 0.15, pid.update(0, now), 1e-9);
    }

    @Test public void aTargetJumpDoesNotKickThroughD() {
        Config.Turret.P = 0;
        run(0.1, 0, 0);
        pid.aimAt(100, 0, now);
        assertEquals(0, step(), 1e-9);
    }

    @Test public void iStaysClamped() {
        Config.Turret.P = 0;
        Config.Turret.D = 0;
        Config.Turret.I = 1;
        pid.aimAt(8, 0, now);
        double power = 0;
        for (int i = 0; i < 50; i++) power = pid.update(0, now += DT);
        assertEquals(TurretPid.MAX_I_POWER, power, 1e-9);
    }

    @Test public void settlesCloseAndStaysThereWithFrictionAndAPullingWire() {
        Config.Turret.I = saved[1]; // the real setting
        friction = 0.06;
        for (double wire : new double[] {-0.08, 0, 0.08}) {
            pull = wire;
            for (double wanted : new double[] {90, 86, 0}) {
                run(1.5, wanted, 0);
                for (int i = 0; i < 300; i++) {
                    run(DT, wanted, 0);
                    assertEquals("wire " + wire, wanted, angle, 0.7);
                }
            }
        }
        assertEquals("", pid.fault());
    }

    @Test public void iKeepsItsPowerOnTarget() {
        Config.Turret.D = 0;
        Config.Turret.I = 1;
        pid.aimAt(2, 0, now);
        for (int i = 0; i < 4; i++) pid.update(0, now += DT);
        assertEquals(0.06, pid.update(1.9, now += DT), 0.02); // built up, and still there
        assertEquals(0.03, pid.update(2.1, now += DT), 0.01); // past the target: half
        pid.aimAt(50, 0, now);
        assertEquals(0.035 * 47.9 > 0.8 ? 0.8 : 0, pid.update(2.1, now += DT), 1e-9);
    }

    @Test public void neverPushesPastALimit() {
        pid.setTarget(400);
        pid.update(180, now);
        assertEquals(0, pid.update(180, now += DT), 0);
        assertTrue(pid.update(170, now += DT) > 0);
        pid.setTarget(0);
        pid.update(190, now += DT);
        assertTrue(pid.update(190, now += DT) < 0);
    }

    @Test public void outOfReachStopsAtTheLimit() {
        Config.Turret.MIN_DEG = -90;
        Config.Turret.MAX_DEG = 90;
        run(2, 120, 0);
        assertEquals(90, angle, 1.5);
        assertFalse(pid.targetReachable());
        assertFalse(pid.onTarget(angle));
    }

    @Test public void aTargetWobblingStraightBehindDoesNotSwingTheTurret() {
        run(3, 178, 0);
        for (int i = 0; i < 300; i++) {
            run(DT, i % 2 == 0 ? 179 : -179, 0);
            assertTrue(angle > 170);
        }
        assertTrue(pid.onTarget(angle));
    }

    @Test public void swingsRoundOnceIfTheTargetStaysPastTheLimit() {
        run(3, 178, 0);
        run(0.3, -175, 0); // 5 past the limit: waits
        assertEquals(180, pid.targetDeg(), 1e-9);
        run(0.4, -175, 0);
        assertEquals(-175, pid.targetDeg(), 1e-9);
        run(4, -175, 0);
        assertTrue(pid.onTarget(angle));
        pid.aimAt(150, 0, now);
        pid.aimAt(-160, 0, now); // 20 past: no waiting
        assertEquals(-160, pid.targetDeg(), 1e-9);
        assertEquals("", pid.fault());
    }

    @Test public void badNumbersHoldTheLastTarget() {
        pid.aimAt(40, 10, now);
        pid.aimAt(Double.NaN, 10, now);
        pid.aimAt(Double.POSITIVE_INFINITY, 0, now);
        assertEquals(40, pid.targetDeg(), 0);
        pid.aimAt(41, Double.NaN, now);
        assertEquals(41, pid.targetDeg(), 0);
        assertEquals(0, pid.update(Double.NaN, now), 0);
        assertTrue(Double.isFinite(step()));
        Config.Turret.P = Double.NaN;
        assertEquals(0, step(), 0);
    }

    @Test public void backwardsMotorTripsTheGuardAndResetClearsIt() {
        wiring = -1;
        run(1.5, 30, 0);
        assertEquals(TurretPid.WRONG_WAY, pid.fault());
        assertTrue("stopped soon, at " + angle, angle > -60);
        assertEquals(0, step(), 0);
        pid.reset();
        assertEquals("", pid.fault());
    }

    @Test public void backwardsMotorTripsWhileTheRobotTurns() {
        wiring = -1;
        double target = 0;
        for (int i = 0; i < 150; i++) {
            target -= 90 * DT;
            pid.aimAt(target, -90, now);
            step();
        }
        assertEquals(TurretPid.WRONG_WAY, pid.fault());
    }

    @Test public void hardReversalsDoNotTripTheGuard() {
        double[] powers = {0.3, 1.0};
        double[] lags = {0.03, 0.08, 0.15, 0.3};
        for (double p : powers) {
            for (double l : lags) {
                Config.Turret.MAX_POWER = p;
                lag = l;
                for (int i = 0; i < 40; i++) {
                    run(0.1 + 0.03 * i, i % 2 == 0 ? 150 : -150, 0);
                    assertEquals("power " + p + " lag " + l, "", pid.fault());
                }
            }
        }
    }

    @Test public void deadEncoderTripsTheStuckGuard() {
        pid.aimAt(90, 0, now);
        for (int i = 0; i < 150; i++) pid.update(0, now += DT);
        assertEquals(TurretPid.STUCK, pid.fault());
    }
}
