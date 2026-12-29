package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.aim.AimMath;
import org.firstinspires.ftc.teamcode.config.Config;

/**
 * The turret's maths: picks the target angle and works out motor power. No hardware in here, so it
 * can be unit tested. Angles in degrees, times in seconds.
 *
 * Power = P * error + I + D * (target speed - turret speed) + TURN_FEEDFORWARD * target speed.
 * D uses speeds, not the change in error, so a jump in the target does not kick the motor.
 */
public final class TurretPid {
    /** Most power the I term may add. */
    static final double MAX_I_POWER = 0.15;
    /** I only works this close to the target. Further away it would build up and overshoot. */
    static final double I_ZONE_DEG = 10.0;
    /** A target just past a limit: stay at the limit until it is this far past... */
    static final double SWING_MARGIN_DEG = 10.0;
    /** ...or has been off target this long, then swing round the other way. */
    static final double SWING_WAIT_S = 0.5;
    /** After a gap this long between loops, start the speed measurement again. */
    static final double MAX_GAP_S = 0.25;

    // Wrong-way guard: driven one way, moved the other way by this much, and not just slowing down.
    static final double GUARD_POWER = 0.08;
    static final double GUARD_DEG = 15.0;
    static final double GUARD_WINDOW_S = 0.5;
    static final double GUARD_SPEED_MARGIN = 30.0;
    // Stuck guard: near full power this long with no encoder movement.
    static final double STUCK_POWER = 0.15;
    static final double STUCK_DEG = 1.0;
    static final double STUCK_S = 1.0;

    // TURRET_DIRECTION flips power and encoder together, so it can never cause or fix this.
    static final String WRONG_WAY = "TURRET WENT THE WRONG WAY: check the motor wires and encoder cable"
            + " (changing TURRET_DIRECTION cannot fix this)";
    static final String STUCK = "TURRET NOT MOVING: check for a jam, the motor wires and the encoder cable";

    private double wantedDeg;
    private double targetDeg;
    private double targetRate;
    private double offTargetSinceS = Double.NaN;

    private double lastAngle;
    private double lastTimeS;
    private double lastPower;
    private double iPower;
    private double lastError;
    private String fault = "";

    private double guardSign;
    private double guardAngle;
    private double guardTimeS;
    private double guardSpeed;
    private double stuckAngle;
    private double stuckSinceS;

    public TurretPid() {
        clearMotion();
    }

    /** Sets the angle to point at and how fast it is changing. Bad numbers keep the last target. */
    public void aimAt(double angleDeg, double rateDegPerS, double nowS) {
        double min = Config.Turret.MIN_DEG;
        double max = Config.Turret.MAX_DEG;
        double stay = AimMath.chooseWithMargin(angleDeg, targetDeg, min, max, SWING_MARGIN_DEG);
        double best = AimMath.chooseTurretAngle(angleDeg, targetDeg, min, max);
        if (!Double.isFinite(stay) || !Double.isFinite(best)) {
            hold();
            return;
        }

        // Parked at a limit while the other side could really reach the target: wait, then swing.
        if (missDeg(angleDeg, stay) > Config.Turret.ON_TARGET_DEG && missDeg(angleDeg, best) < 0.01) {
            if (Double.isNaN(offTargetSinceS)) offTargetSinceS = nowS;
            if (nowS - offTargetSinceS >= SWING_WAIT_S) stay = best;
        } else {
            offTargetSinceS = Double.NaN;
        }

        wantedDeg = angleDeg;
        targetDeg = stay;
        // Sitting at a limit, the turret should not try to follow the target's motion.
        boolean following = missDeg(angleDeg, stay) < 0.01;
        targetRate = following && Double.isFinite(rateDegPerS) ? rateDegPerS : 0.0;
    }

    /** Keeps the last target, as a still target. */
    public void hold() {
        targetRate = 0.0;
        offTargetSinceS = Double.NaN;
    }

    /** Makes this angle the target. */
    public void setTarget(double angleDeg) {
        hold();
        if (!Double.isFinite(angleDeg)) return;
        wantedDeg = angleDeg;
        targetDeg = angleDeg;
    }

    /** Call once per loop. Returns the motor power. */
    public double update(double angleDeg, double nowS) {
        if (!fault.isEmpty()) return 0.0;
        if (!Double.isFinite(angleDeg) || !Double.isFinite(nowS)) {
            clearMotion();
            return 0.0;
        }
        double dt = nowS - lastTimeS;
        if (dt <= 0.0) return lastPower;
        boolean haveSpeed = dt <= MAX_GAP_S; // false on the first call too (dt is NaN)
        double speed = haveSpeed ? (angleDeg - lastAngle) / dt : 0.0;
        if (!haveSpeed) clearMotion();
        lastAngle = angleDeg;
        lastTimeS = nowS;

        if (haveSpeed) checkGuards(angleDeg, speed, nowS);
        lastPower = fault.isEmpty() ? powerFor(angleDeg, speed, haveSpeed ? dt : 0.0) : 0.0;
        return lastPower;
    }

    private double powerFor(double angleDeg, double speed, double dt) {
        double maxPower = Math.min(1.0, Math.abs(Config.Turret.MAX_POWER));
        double error = targetDeg - angleDeg;
        double power = Config.Turret.TURN_FEEDFORWARD * targetRate;
        if (dt > 0.0) power += Config.Turret.D * (targetRate - speed);
        boolean offTarget = Math.abs(error) > Config.Turret.TOLERANCE_DEG;
        if (offTarget) power += Config.Turret.P * error;
        updateI(error, dt, offTarget && Math.abs(power + iPower) < maxPower);
        power += iPower;
        power = clamp(power, -maxPower, maxPower);

        // Never push further past a limit.
        double min = Math.min(Config.Turret.MIN_DEG, Config.Turret.MAX_DEG);
        double max = Math.max(Config.Turret.MIN_DEG, Config.Turret.MAX_DEG);
        if ((angleDeg >= max && power > 0.0) || (angleDeg <= min && power < 0.0)) return 0.0;
        return Double.isFinite(power) ? power : 0.0; // a bad number typed into Panels
    }

    /**
     * I slowly adds power until friction or a pulling wire is beaten. On target it keeps that power,
     * so the turret does not drift off again.
     */
    private void updateI(double error, double dt, boolean grow) {
        // It went past the target, so there was too much.
        if (error * lastError < 0.0) iPower /= 2.0;
        if (error != 0.0) lastError = error;

        if (grow) iPower += Config.Turret.I * error * dt;
        boolean useI = Config.Turret.I != 0.0 && Math.abs(error) <= I_ZONE_DEG && Double.isFinite(iPower);
        iPower = useI ? clamp(iPower, -MAX_I_POWER, MAX_I_POWER) : 0.0;
    }

    /** Looks at what the last power actually did. */
    private void checkGuards(double angle, double speed, double nowS) {
        double sign = Math.abs(lastPower) >= GUARD_POWER ? Math.signum(lastPower) : 0.0;
        double wrongSpeed = -sign * speed;
        if (sign != guardSign) {
            // Just changed direction. It may still be coasting, so remember how fast.
            guardSign = sign;
            startGuard(angle, nowS, Math.max(0.0, wrongSpeed));
        } else if (sign * (angle - guardAngle) >= 0.0 || nowS - guardTimeS > GUARD_WINDOW_S) {
            startGuard(angle, nowS, 0.0);
        } else if (sign * (guardAngle - angle) > GUARD_DEG && wrongSpeed > guardSpeed + GUARD_SPEED_MARGIN) {
            fault = WRONG_WAY;
        }

        double nearFull = Math.max(STUCK_POWER, 0.9 * Math.min(1.0, Math.abs(Config.Turret.MAX_POWER)));
        if (Math.abs(lastPower) < nearFull || Double.isNaN(stuckAngle)
                || Math.abs(angle - stuckAngle) > STUCK_DEG) {
            stuckAngle = angle;
            stuckSinceS = nowS;
        } else if (nowS - stuckSinceS > STUCK_S) {
            fault = STUCK;
        }
    }

    private void startGuard(double angle, double nowS, double coastSpeed) {
        guardAngle = angle;
        guardTimeS = nowS;
        guardSpeed = coastSpeed;
    }

    /** Forgets speed and I. Needed when the encoder zero moves. Keeps the target and any fault. */
    public void clearMotion() {
        lastAngle = Double.NaN;
        lastTimeS = Double.NaN;
        lastPower = 0.0;
        iPower = 0.0;
        lastError = 0.0;
        guardSign = 0.0;
        stuckAngle = Double.NaN;
    }

    /** clearMotion() and also clears a fault. */
    public void reset() {
        clearMotion();
        fault = "";
    }

    public double targetDeg() { return targetDeg; }

    /** The target is inside the limits (or so close to one that it makes no difference). */
    public boolean targetReachable() {
        return missDeg(wantedDeg, targetDeg) <= Config.Turret.ON_TARGET_DEG;
    }

    public boolean onTarget(double angleDeg) {
        return fault.isEmpty() && missDeg(wantedDeg, angleDeg) <= Config.Turret.ON_TARGET_DEG;
    }

    /** "" if fine. */
    public String fault() { return fault; }

    private static double missDeg(double a, double b) {
        return Math.abs(AimMath.wrapDeg(a - b));
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
