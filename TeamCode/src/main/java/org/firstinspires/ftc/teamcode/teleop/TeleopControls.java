package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystems.ShootSequence;

/**
 * Turns gamepad buttons into decisions. No hardware in here, so every rule is unit tested.
 * Mechanism buttons work on either gamepad, except:
 *   gamepad 1 only  driving, D-pad up = fast/slow, and left bumper = outtake
 *   gamepad 2 only  bumpers = turret adjustment, and Y = one automatic shot
 */
public final class TeleopControls {
    /** What the intake motor is doing. FEEDING is ShootSequence pushing pollen into the flywheels. */
    public enum IntakeState { STOPPED, IN, OUT, FEEDING }

    /** What the robot should do this loop. */
    public static final class Actions {
        public double strafe, forward, turn;
        public IntakeState intake = IntakeState.STOPPED;
        public boolean flywheelsOn;
        public boolean gateOpen;
        public boolean toggleFlowerBar;
        /** +1 raises both flywheel targets one step, -1 lowers them. */
        public int rpmSteps;
        /** +1 moves the turret aim one step left, -1 one step right. */
        public int turretSteps;
        public boolean reset;
        /** X was held even longer. Only matters while aiming with the backup. */
        public boolean returnToPinpoint;
        /** Init only: the turret is straight ahead right now. */
        public boolean zeroTurret;
        /** Init only: the driver picked the other alliance. */
        public boolean allianceChanged;
    }

    private final ShootSequence shootSequence = new ShootSequence();
    private final AutoShot autoShot = new AutoShot();
    private HoldButton holdX = new HoldButton(Config.Field.RESET_HOLD_S);
    private final HoldButton holdXLong = new HoldButton(Config.Field.PINPOINT_RETURN_HOLD_S);

    private Alliance alliance;
    private boolean fast = true;
    private boolean flywheelsWanted = true;
    private boolean gateOpen;
    private boolean wasShooting;
    private boolean ignoreXUntilReleased;

    private Pad last1;
    private Pad last2;
    private Pad fresh1 = new Pad(); // each gamepad's own new presses
    private Pad fresh2 = new Pad();

    /** Starts on this alliance until the driver picks another. */
    public TeleopControls(Alliance startAlliance) { alliance = startAlliance; }

    public Alliance alliance() { return alliance; }

    public boolean isFast() { return fast; }

    public ShootSequence.State shootState() { return shootSequence.state(); }

    /** Call every loop before the match starts. */
    public Actions duringInit(Pad pad1, Pad pad2, double nowS) {
        Pad fresh = findNewPresses(pad1, pad2);
        Actions actions = new Actions();

        Alliance before = alliance;
        if (fresh.dpadLeft) alliance = Alliance.RED;
        else if (fresh.dpadRight) alliance = Alliance.BLUE;
        actions.allianceChanged = alliance != before;

        actions.zeroTurret = holdX.update(pad1.x || pad2.x, nowS);
        return actions;
    }

    /** Call once when the match starts. Presses made before now do not count. */
    public void start(Pad pad1, Pad pad2) {
        last1 = pad1;
        last2 = pad2;
        ignoreXUntilReleased = pad1.x || pad2.x;
        holdX = new HoldButton(Config.Field.RESET_HOLD_S);
    }

    /** Call every loop during the match. */
    public Actions whileRunning(Pad pad1, Pad pad2, boolean atSpeed, double nowS) {
        Pad fresh = findNewPresses(pad1, pad2);
        Pad held = Pad.either(pad1, pad2);
        Actions actions = new Actions();

        decideDrive(actions, pad1);
        decideReset(actions, held.x, nowS);
        decideShooting(actions, held, fresh, pad1.leftBumper, atSpeed, nowS);
        actions.turretSteps = (fresh2.leftBumper ? 1 : 0) - (fresh2.rightBumper ? 1 : 0);
        actions.toggleFlowerBar = fresh.a;
        actions.rpmSteps = (fresh.dpadRight ? 1 : 0) - (fresh.dpadLeft ? 1 : 0);
        return actions;
    }

    /** Sticks go straight to power: no ramp and no curve. */
    private void decideDrive(Actions actions, Pad driver) {
        if (fresh1.dpadUp) fast = !fast;
        double speed = fast ? Config.Drive.FULL_SPEED : Config.Drive.SLOW_SPEED;
        actions.strafe = driver.leftStickX * speed;
        actions.forward = -driver.leftStickY * speed; // pushing a stick up reads negative
        actions.turn = driver.rightStickX * speed;
    }

    private void decideReset(Actions actions, boolean xHeld, double nowS) {
        if (!xHeld) ignoreXUntilReleased = false;
        boolean pressed = xHeld && !ignoreXUntilReleased;
        actions.reset = holdX.update(pressed, nowS);
        actions.returnToPinpoint = holdXLong.update(pressed, nowS);
    }

    private void decideShooting(Actions actions, Pad held, Pad fresh, boolean outtake,
                                boolean atSpeed, double nowS) {
        boolean triggerHeld = held.leftTrigger > Config.Drive.TRIGGER_DEADBAND;
        boolean feeding = shootSequence.state() == ShootSequence.State.FEEDING;
        // The trigger takes over from an automatic shot. Outtake cancels it.
        boolean autoShooting = autoShot.update(fresh2.y, triggerHeld || outtake, feeding, nowS);
        boolean shooting = triggerHeld || autoShooting;
        ShootSequence.Output shot = shootSequence.update(shooting, atSpeed, nowS);

        if (fresh.dpadDown) flywheelsWanted = !flywheelsWanted;
        actions.flywheelsOn = flywheelsWanted || shot.flywheel;

        // Shooting owns the gate. Letting go always closes it.
        if (shooting) gateOpen = shot.gateOpen;
        else if (wasShooting) gateOpen = false;
        else if (fresh.b) gateOpen = !gateOpen;
        actions.gateOpen = gateOpen;
        wasShooting = shooting;

        actions.intake = decideIntake(held, outtake, shooting, shot.feed);
    }

    /** Outtake wins so a jam can always be cleared, then shooting, then intake. */
    private static IntakeState decideIntake(Pad held, boolean outtake, boolean shooting, boolean feed) {
        if (outtake) return IntakeState.OUT;
        if (shooting) return feed ? IntakeState.FEEDING : IntakeState.STOPPED;
        if (held.rightTrigger > Config.Drive.TRIGGER_DEADBAND) return IntakeState.IN;
        return IntakeState.STOPPED;
    }

    /** Moves both flywheel targets in Config, so Panels, telemetry and the motors all agree. */
    public static void changeRpm(int steps) {
        if (steps == 0) return;
        double change = steps * Config.Flywheel.RPM_STEP;
        Config.Flywheel.LOWER_RPM = Math.max(0.0, Config.Flywheel.LOWER_RPM + change);
        Config.Flywheel.UPPER_RPM = Math.max(0.0, Config.Flywheel.UPPER_RPM + change);
    }

    /** Each gamepad is compared with itself, so holding a button on one never blocks the other. */
    private Pad findNewPresses(Pad pad1, Pad pad2) {
        if (last1 == null) last1 = pad1;
        if (last2 == null) last2 = pad2;
        fresh1 = pad1.newPresses(last1);
        fresh2 = pad2.newPresses(last2);
        Pad fresh = Pad.either(fresh1, fresh2);
        last1 = pad1;
        last2 = pad2;
        return fresh;
    }
}
