package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystems.ShootSequence;
import org.firstinspires.ftc.teamcode.teleop.TeleopControls.Actions;
import org.firstinspires.ftc.teamcode.teleop.TeleopControls.IntakeState;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class TeleopControlsTest {
    private static final double HOLD = Config.Field.RESET_HOLD_S;
    private static final double EPS = 1e-9;

    private double savedLower, savedUpper;
    private TeleopControls controls;
    private Pad p1, p2;
    private double now;

    @Before public void setUp() {
        savedLower = Config.Flywheel.LOWER_RPM;
        savedUpper = Config.Flywheel.UPPER_RPM;
        newMatch();
        start();
    }

    @After public void restoreConfig() {
        Config.Flywheel.LOWER_RPM = savedLower;
        Config.Flywheel.UPPER_RPM = savedUpper;
    }

    private void newMatch() {
        controls = new TeleopControls(Alliance.RED);
        release();
        now = 0.0;
    }

    private void release() {
        p1 = new Pad();
        p2 = new Pad();
    }

    private void start() {
        controls.start(copy(p1), copy(p2));
    }

    /** One loop with the current buttons. */
    private Actions run(boolean atSpeed) {
        now += 0.02;
        return controls.whileRunning(copy(p1), copy(p2), atSpeed, now);
    }

    private Actions run() { return run(false); }

    private Actions runInit() {
        now += 0.02;
        return controls.duringInit(copy(p1), copy(p2), now);
    }

    private Pad pad(int number) { return number == 1 ? p1 : p2; }

    /** Teleop makes a new Pad every loop, so the tests do too. */
    private static Pad copy(Pad from) {
        Pad to = Pad.either(from, new Pad());
        to.start = from.start;
        to.leftStickX = from.leftStickX;
        to.leftStickY = from.leftStickY;
        to.rightStickX = from.rightStickX;
        return to;
    }

    // ---- Driving ----

    @Test public void sticksGoStraightToFullPowerOnTheFirstLoop() {
        p1.leftStickY = -1.0;
        p1.leftStickX = 0.3;
        p1.rightStickX = -0.7;
        Actions a = run();
        assertTrue(controls.isFast());
        assertEquals(Config.Drive.FULL_SPEED, a.forward, EPS);
        assertEquals(0.3 * Config.Drive.FULL_SPEED, a.strafe, EPS);
        assertEquals(-0.7 * Config.Drive.FULL_SPEED, a.turn, EPS);
    }

    @Test public void gamepad2SticksDoNotDrive() {
        p2.leftStickY = -1.0;
        p2.leftStickX = 1.0;
        p2.rightStickX = 1.0;
        Actions a = run();
        assertEquals(0.0, a.forward, EPS);
        assertEquals(0.0, a.strafe, EPS);
        assertEquals(0.0, a.turn, EPS);
    }

    @Test public void dpadUpTogglesSpeedOncePerPressOnGamepad1Only() {
        p1.leftStickY = -1.0;
        p1.dpadUp = true;
        assertEquals(Config.Drive.SLOW_SPEED, run().forward, EPS);
        assertEquals("held must not repeat", Config.Drive.SLOW_SPEED, run().forward, EPS);
        p1.dpadUp = false;
        run();
        p1.dpadUp = true;
        assertEquals(Config.Drive.FULL_SPEED, run().forward, EPS);
        p2.dpadUp = true;
        assertEquals("the operator cannot slow the driver", Config.Drive.FULL_SPEED, run().forward, EPS);
    }

    @Test public void allianceIsKeptWhenTeleopRestarts() {
        assertEquals(Alliance.BLUE, new TeleopControls(Alliance.BLUE).alliance());
    }

    // ---- Intake ----

    @Test public void intakeAndOuttakeWorkOnEitherGamepad() {
        for (int n = 1; n <= 2; n++) {
            release();
            assertEquals(IntakeState.STOPPED, run().intake);
            pad(n).rightTrigger = 1.0;
            assertEquals(IntakeState.IN, run().intake);
            release();
            p1.leftBumper = true; // outtake is gamepad 1 only
            assertEquals(IntakeState.OUT, run().intake);
        }
    }

    @Test public void outtakeBeatsIntake() {
        p1.rightTrigger = 1.0;
        p1.leftBumper = true;
        assertEquals(IntakeState.OUT, run().intake);
    }

    @Test public void lightTriggerTouchDoesNothing() {
        p1.rightTrigger = Config.Drive.TRIGGER_DEADBAND;
        p1.leftTrigger = Config.Drive.TRIGGER_DEADBAND;
        Actions a = run(true);
        assertEquals(IntakeState.STOPPED, a.intake);
        assertFalse(a.gateOpen);
    }

    // ---- Shooting ----

    @Test public void shootOpensGateThenFeedsAtSpeedThenClosesOnEitherGamepad() {
        for (int n = 1; n <= 2; n++) {
            release();
            run();
            pad(n).leftTrigger = 1.0;
            Actions a = run(false);
            assertTrue(a.flywheelsOn);
            assertTrue(a.gateOpen);
            assertEquals(IntakeState.STOPPED, a.intake);
            assertEquals(ShootSequence.State.SPINNING_UP, controls.shootState());

            assertEquals("waits for the gate to open", IntakeState.STOPPED, run(true).intake);
            now += Config.Feed.GATE_OPEN_S;
            assertEquals(IntakeState.FEEDING, run(true).intake);
            assertEquals("keeps feeding when a shot slows the wheel",
                    IntakeState.FEEDING, run(false).intake);

            release();
            a = run(true);
            assertFalse(a.gateOpen);
            assertEquals(IntakeState.STOPPED, a.intake);
            assertEquals(ShootSequence.State.IDLE, controls.shootState());
        }
    }

    @Test public void intakeTriggerCannotFeedEarlyWhileShooting() {
        p1.leftTrigger = 1.0;
        p2.rightTrigger = 1.0;
        assertEquals(IntakeState.STOPPED, run(false).intake);
    }

    @Test public void outtakeClearsAJamWhileShootingThenFeedingResumes() {
        p1.leftTrigger = 1.0;
        run(true);
        now += Config.Feed.GATE_OPEN_S;
        assertEquals(IntakeState.FEEDING, run(true).intake);
        p1.leftBumper = true;
        assertEquals(IntakeState.OUT, run(true).intake);
        p1.leftBumper = false;
        assertEquals(IntakeState.FEEDING, run(true).intake);
    }

    @Test public void flywheelsStartOnAndDpadDownTogglesOnEitherGamepad() {
        assertTrue(run().flywheelsOn);
        for (int n = 1; n <= 2; n++) {
            pad(n).dpadDown = true;
            assertFalse(run().flywheelsOn);
            assertFalse("held must not repeat", run().flywheelsOn);
            release();
            assertFalse(run().flywheelsOn);
            pad(n).dpadDown = true;
            assertTrue(run().flywheelsOn);
            release();
            run();
        }
    }

    @Test public void dpadDownDoesNotChangeDriveSpeed() {
        p1.dpadDown = true;
        run();
        assertTrue(controls.isFast());
    }

    @Test public void flywheelsReturnToOffAfterShooting() {
        p1.dpadDown = true;
        run();
        release();
        p1.leftTrigger = 1.0;
        assertTrue(run().flywheelsOn);
        release();
        assertFalse(run().flywheelsOn);
    }

    @Test public void flywheelsStayOnAfterShooting() {
        p1.leftTrigger = 1.0;
        run();
        release();
        assertTrue(run().flywheelsOn);
    }

    // ---- Gate and flower bar ----

    @Test public void bTogglesGateOnEitherGamepad() {
        for (int n = 1; n <= 2; n++) {
            pad(n).b = true;
            assertTrue(run().gateOpen);
            assertTrue("held must not repeat", run().gateOpen);
            release();
            assertTrue(run().gateOpen);
            pad(n).b = true;
            assertFalse(run().gateOpen);
            release();
            run();
        }
    }

    @Test public void shootingOwnsTheGate() {
        p2.leftTrigger = 1.0;
        run();
        p1.b = true;
        assertTrue(run().gateOpen);
        p2.leftTrigger = 0.0;
        assertFalse("release closes the gate even with B down", run().gateOpen);
        assertFalse(run().gateOpen);
    }

    @Test public void releaseClosesAGateThatWasOpenBeforeShooting() {
        p1.b = true;
        run();
        release();
        p1.leftTrigger = 1.0;
        run();
        release();
        assertFalse(run().gateOpen);
    }

    @Test public void aTogglesFlowerBarOncePerPressOnEitherGamepad() {
        for (int n = 1; n <= 2; n++) {
            pad(n).a = true;
            assertTrue(run().toggleFlowerBar);
            assertFalse(run().toggleFlowerBar);
            release();
            assertFalse(run().toggleFlowerBar);
        }
    }

    @Test public void holdingAOnOneGamepadDoesNotBlockTheOther() {
        p1.a = true;
        run();
        p2.a = true;
        assertTrue(run().toggleFlowerBar);
    }

    @Test public void pairingAGamepadMovesNothing() {
        p1.start = p1.a = true;
        p2.start = p2.b = true;
        Actions a = run();
        assertFalse(a.toggleFlowerBar);
        assertFalse(a.gateOpen);

        p1.start = p2.start = false; // Start let go first
        a = run();
        assertFalse(a.toggleFlowerBar);
        assertFalse(a.gateOpen);
    }

    // ---- Flywheel RPM ----

    @Test public void dpadRightAndLeftStepRpmOncePerPressOnEitherGamepad() {
        for (int n = 1; n <= 2; n++) {
            pad(n).dpadRight = true;
            assertEquals(1, run().rpmSteps);
            assertEquals("held must not repeat", 0, run().rpmSteps);
            release();
            assertEquals(0, run().rpmSteps);
            pad(n).dpadLeft = true;
            assertEquals(-1, run().rpmSteps);
            assertEquals("held must not repeat", 0, run().rpmSteps);
            release();
            run();
        }
    }

    @Test public void rpmStepChangesBothTargetsInConfig() {
        Config.Flywheel.LOWER_RPM = 3000.0;
        Config.Flywheel.UPPER_RPM = 4000.0;
        TeleopControls.changeRpm(1);
        assertEquals(3020.0, Config.Flywheel.LOWER_RPM, EPS);
        assertEquals(4020.0, Config.Flywheel.UPPER_RPM, EPS);
        TeleopControls.changeRpm(-1);
        TeleopControls.changeRpm(0);
        assertEquals(3000.0, Config.Flywheel.LOWER_RPM, EPS);
        assertEquals(4000.0, Config.Flywheel.UPPER_RPM, EPS);
    }

    @Test public void rpmNeverGoesBelowZero() {
        Config.Flywheel.LOWER_RPM = 5.0;
        Config.Flywheel.UPPER_RPM = 0.0;
        TeleopControls.changeRpm(-1);
        assertEquals(0.0, Config.Flywheel.LOWER_RPM, EPS);
        assertEquals(0.0, Config.Flywheel.UPPER_RPM, EPS);
    }

    // ---- Reset ----

    @Test public void holdingXResetsOncePerHoldOnEitherGamepad() {
        for (int n = 1; n <= 2; n++) {
            release();
            run();
            pad(n).x = true;
            Actions a = run();
            assertFalse(a.reset);
            now += HOLD;
            a = run();
            assertTrue(a.reset);
            assertFalse("the turret may be off centre here", a.zeroTurret);
            now += 5.0;
            a = run();
            assertFalse("one reset per hold", a.reset);
        }
    }

    @Test public void tappingXDoesNotReset() {
        p1.x = true;
        run();
        release();
        now += HOLD;
        Actions a = run();
        assertFalse(a.reset);
    }

    // ---- Init, and init to running ----

    @Test public void allianceIsRedUntilChangedOnEitherGamepad() {
        for (int n = 1; n <= 2; n++) {
            newMatch();
            assertFalse(runInit().allianceChanged);
            assertEquals(Alliance.RED, controls.alliance());

            pad(n).dpadRight = true;
            assertTrue(runInit().allianceChanged);
            assertEquals(Alliance.BLUE, controls.alliance());
            assertFalse(runInit().allianceChanged);

            release();
            runInit();
            pad(n).dpadLeft = true;
            assertTrue(runInit().allianceChanged);
            assertEquals(Alliance.RED, controls.alliance());
        }
    }

    @Test public void holdingXInInitZeroesTheTurretAndDoesNotReset() {
        for (int n = 1; n <= 2; n++) {
            newMatch();
            pad(n).x = true;
            assertFalse(runInit().zeroTurret);
            now += HOLD;
            Actions a = runInit();
            assertTrue(a.zeroTurret);
            assertFalse(a.reset);
            assertFalse(runInit().zeroTurret);
        }
    }

    @Test public void initMovesNoMechanism() {
        newMatch();
        runInit();
        p1.a = p1.b = p1.leftBumper = p1.dpadUp = p1.dpadDown = p1.dpadRight = true;
        p1.leftTrigger = p1.rightTrigger = 1.0;
        p1.leftStickY = -1.0;
        Actions a = runInit();
        assertFalse(a.flywheelsOn);
        assertFalse(a.gateOpen);
        assertFalse(a.toggleFlowerBar);
        assertEquals(0, a.rpmSteps);
        assertEquals(IntakeState.STOPPED, a.intake);
        assertEquals(0.0, a.forward, EPS);

        release();
        start();
        a = run();
        assertTrue(controls.isFast());
        assertTrue(a.flywheelsOn);
        assertFalse(a.gateOpen);
        assertEquals(0, a.rpmSteps);
    }

    @Test public void buttonsHeldThroughStartDoNothingUntilPressedAgain() {
        newMatch();
        runInit();
        p1.dpadRight = p1.dpadUp = p1.dpadDown = p1.a = p1.b = p1.x = true;
        runInit();
        start();
        Actions first = run();
        now += 2 * HOLD;
        Actions later = run();
        for (Actions a : new Actions[] {first, later}) {
            assertEquals(0, a.rpmSteps);
            assertTrue(a.flywheelsOn);
            assertFalse(a.gateOpen);
            assertFalse(a.toggleFlowerBar);
            assertFalse(a.reset);
        }
        assertTrue(controls.isFast());

        release();
        run();
        p1.dpadRight = p1.x = true;
        Actions a = run();
        assertEquals(1, a.rpmSteps);
    }

    @Test public void dpadLeftRightAfterStartNeverChangesAlliance() {
        p1.dpadRight = true;
        run();
        assertEquals(Alliance.RED, controls.alliance());
    }

    // ---- Gamepad 2 only ----

    @Test public void gamepad2BumpersStepTheTurretOncePerPressAndDoNotOuttake() {
        p2.leftBumper = true;
        Actions a = run();
        assertEquals(1, a.turretSteps);
        assertEquals(IntakeState.STOPPED, a.intake);
        assertEquals("held must not repeat", 0, run().turretSteps);
        release();
        run();
        p2.rightBumper = true;
        assertEquals(-1, run().turretSteps);
    }

    @Test public void gamepad1BumpersDoNotMoveTheTurret() {
        p1.leftBumper = p1.rightBumper = true;
        assertEquals(0, run().turretSteps);
    }

    @Test public void gamepad2YShootsOnceThenClosesTheGateByItself() {
        p2.y = true;
        Actions a = run(true);
        assertTrue(a.gateOpen);
        assertTrue(a.flywheelsOn);
        assertEquals("gate still opening", IntakeState.STOPPED, a.intake);
        release();
        now += Config.Feed.GATE_OPEN_S;
        assertEquals(IntakeState.FEEDING, run(true).intake);
        run(true);
        now += Config.Feed.AUTO_SHOT_S;
        a = run(true);
        assertFalse(a.gateOpen);
        assertEquals(IntakeState.STOPPED, a.intake);
        assertFalse(run(true).gateOpen);
    }

    @Test public void yAgainOrOuttakeCancelsAnAutomaticShot() {
        for (int way = 0; way < 2; way++) {
            release();
            run();
            p2.y = true;
            assertTrue(run().gateOpen);
            release();
            assertTrue(run().gateOpen);
            if (way == 0) p2.y = true; else p1.leftBumper = true;
            assertFalse(run().gateOpen);
            release();
            assertFalse(run().gateOpen);
        }
    }

    @Test public void triggerTakesOverFromAnAutomaticShot() {
        p2.y = true;
        run(true);
        release();
        p1.leftTrigger = 1.0;
        run(true);
        now += Config.Feed.GATE_OPEN_S + Config.Feed.AUTO_SHOT_S + 5.0;
        assertEquals("feeds as long as it is held", IntakeState.FEEDING, run(true).intake);
        release();
        assertFalse(run(true).gateOpen);
    }

    @Test public void automaticShotEndsEvenIfFeedingNeverStarts() {
        AutoShot shot = new AutoShot();
        assertTrue(shot.update(true, false, false, 0.0));
        assertTrue(shot.update(false, false, false, 5.0));
        assertFalse(shot.update(false, false, false, AutoShot.GIVE_UP_S + 0.1));
        assertEquals(AutoShot.State.IDLE, shot.state());
    }

    @Test public void gamepad1YDoesNothing() {
        p1.y = true;
        assertFalse(run().gateOpen);
    }

    @Test public void holdingXLongerAsksForThePinpointOnce() {
        p1.x = true;
        run();
        now += HOLD;
        Actions a = run();
        assertTrue(a.reset);
        assertFalse(a.returnToPinpoint);
        now += Config.Field.PINPOINT_RETURN_HOLD_S;
        a = run();
        assertTrue(a.returnToPinpoint);
        assertFalse(a.reset);
        assertFalse(run().returnToPinpoint);
    }
}
