package org.firstinspires.ftc.teamcode.aim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class BackupAimTest {
    @Test public void theTurretTurnsOppositeToTheRobot() {
        HeadingLock lock = new HeadingLock();
        lock.lock(10.0, 46.0, 0.0);
        assertEquals(46.0, lock.turretDeg(), 1e-9);
        lock.update(40.0, 0.1); // robot turned 30 left, so the turret must go 30 right
        assertEquals(16.0, lock.turretDeg(), 1e-9);
        assertTrue(lock.turretRateDegPerS() < 0.0);
    }

    @Test public void facingTheHiveLocksStraightAhead() {
        HeadingLock lock = new HeadingLock();
        lock.lock(-75.0, 0.0, 0.0);
        lock.update(-95.0, 0.1);
        assertEquals(20.0, lock.turretDeg(), 1e-9);
    }

    @Test public void theHeadingMayWrapPast180() {
        HeadingLock lock = new HeadingLock();
        lock.lock(175.0, 0.0, 0.0);
        lock.update(-175.0, 0.1); // 10 degrees left, not 350 right
        assertEquals(-10.0, lock.turretDeg(), 1e-9);
        assertEquals(-30.0, lock.turretRateDegPerS(), 1e-9); // 100 deg/s, smoothed by 0.3
    }

    @Test public void turnRateSettlesToTheRealRate() {
        HeadingLock lock = new HeadingLock();
        lock.lock(0.0, 0.0, 0.0);
        for (int i = 1; i <= 50; i++) lock.update(i, i * 0.01); // 100 deg/s
        assertEquals(-100.0, lock.turretRateDegPerS(), 0.1);
    }

    @Test public void aShortDropoutGoesBackToThePinpoint() {
        AimSource source = new AimSource();
        source.update(true, 0.0);
        source.update(false, 0.1);
        assertEquals(AimSource.State.PINPOINT, source.update(true, 0.2));
    }

    @Test public void aLongDropoutStaysOnBackupUntilReset() {
        AimSource source = new AimSource();
        source.update(true, 0.0);
        assertEquals(AimSource.State.BACKUP, source.update(false, 0.3));
        assertEquals("its position is wrong after losing power",
                AimSource.State.BACKUP, source.update(true, 0.4));
        source.usePinpoint();
        assertEquals(AimSource.State.PINPOINT, source.update(true, 0.5));
    }

    @Test public void neverHavingAPinpointAlsoGoesToBackup() {
        AimSource source = new AimSource();
        assertEquals(AimSource.State.PINPOINT, source.update(false, 100.0));
        assertEquals(AimSource.State.BACKUP, source.update(false, 100.3));
    }

    @Test public void clearedLockIsNotLocked() {
        HeadingLock lock = new HeadingLock();
        assertFalse(lock.isLocked());
        lock.lock(0, 0, 0);
        assertTrue(lock.isLocked());
        lock.clear();
        assertFalse(lock.isLocked());
    }
}
