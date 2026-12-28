package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.aim.AimMath;
import org.firstinspires.ftc.teamcode.config.Config;

/**
 * The turret motor and its encoder. 0 degrees = straight ahead, positive = counter-clockwise from
 * above. The turret must point straight ahead the first time an OpMode is initialised after the
 * robot turns on. That zero is then remembered, so restarting an OpMode with the turret turned
 * does not spoil it. zeroHere() sets a new one.
 *
 * Choose a mode with aimAt() or hold(), then call update() once per loop.
 *
 *   HOLDING  stay at the last target angle (the mode at start)
 *   AIMING   follow a field position
 *   FAULT    motor off. Only resetController() leaves this mode.
 */
public final class Turret {
    public enum Mode { HOLDING, AIMING, FAULT }

    /** A hub that lost power counts from 0 again: a jump to within 5 degrees of 0 means that. */
    private static final double RESTARTED_WITHIN_DEG = 5.0;
    private static final double RESTARTED_JUMP_DEG = 20.0;

    private final DcMotorEx motor;
    private final LiveMotor power;
    private final TurretPid pid = new TurretPid();
    private Mode mode = Mode.HOLDING;
    /** Encoder count when straight ahead. Static, so it is kept between OpModes. Null = not set. */
    private static Integer zeroTicks;
    private double angleDeg;
    private int reconnects = HubReconnect.count();
    private double nudgeDeg;
    private double aimDeg;

    public Turret(HardwareMap hardwareMap) {
        this(hardwareMap.tryGet(DcMotorEx.class, Config.Names.TURRET));
    }

    Turret(DcMotorEx turretMotor) {
        motor = turretMotor;
        power = motor == null ? null : new LiveMotor(motor);
        if (motor == null) return;
        motor.setDirection(Config.Names.TURRET_DIRECTION);
        motor.setPower(0.0);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // our own PID; the encoder still reads
        if (zeroTicks == null) zeroTicks = motor.getCurrentPosition();
        readAngle();
        pid.setTarget(angleDeg); // stay here until told to aim
        aimDeg = angleDeg;
    }

    /** For tests: as if the robot had just been turned on. */
    static void forgetZero() { zeroTicks = null; }

    /** Point at a field position. Pose in inches and radians, velocity in in/s and rad/s. */
    public void aimAt(double x, double y, double headingRad, double vx, double vy, double omegaRadPerS,
                      double targetX, double targetY) {
        double angle = AimMath.angleToTargetDeg(x, y, headingRad, targetX, targetY);
        double rate = AimMath.targetRateDegPerS(x, y, vx, vy, omegaRadPerS, targetX, targetY);
        aimAtAngle(angle, rate);
    }

    /** Point at an angle from the robot's front that is changing at this rate (degrees/second). */
    public void aimAtAngle(double degrees, double rateDegPerS) {
        if (!Double.isNaN(degrees) && !Double.isInfinite(degrees)) aimDeg = degrees;
        pid.aimAt(AimMath.wrapDeg(degrees + Config.Turret.AIM_OFFSET_DEG + nudgeDeg), rateDegPerS, now());
        changeMode(Mode.AIMING);
    }

    /** The last angle asked for, before the aim offset and nudge are added. */
    public double aimDeg() { return aimDeg; }

    /** Moves the aim by hand, positive = left. Kept until resetController() or zeroHere(). */
    public void nudge(double degrees) {
        nudgeDeg += degrees;
        // While holding there is no field target to add it to, so move the held angle.
        if (mode == Mode.HOLDING) {
            pid.setTarget(Math.max(Config.Turret.MIN_DEG,
                    Math.min(Config.Turret.MAX_DEG, pid.targetDeg() + degrees)));
        }
    }

    public double nudgeDeg() { return nudgeDeg; }

    /** Stay at the last target angle. Safe to call every loop. */
    public void hold() {
        pid.hold();
        changeMode(Mode.HOLDING);
    }

    /** Once per loop. The only place the encoder is read each loop while running. */
    public void update() {
        if (motor == null) return;
        readAngle();
        switch (mode) {
            case HOLDING:
            case AIMING:
                // The mode chose the target. Getting there is the same job for both.
                power.setPower(pid.update(angleDeg, now()));
                if (!pid.fault().isEmpty()) mode = Mode.FAULT;
                break;
            case FAULT:
                power.setPower(0.0);
                break;
        }
    }

    /** For init: reads the angle without driving the motor. */
    public void readAngleOnly() { readAngle(); }

    /** The way the turret points right now becomes straight ahead. Does not clear a fault. */
    public void zeroHere() {
        if (motor != null) zeroTicks = motor.getCurrentPosition();
        angleDeg = 0.0;
        nudgeDeg = 0.0;
        aimDeg = 0.0;
        pid.clearMotion();
        pid.setTarget(0.0);
        changeMode(Mode.HOLDING);
    }

    /** Clears the PID, the nudge and any fault, and holds where it is now. Keeps the encoder zero. */
    public void resetController() {
        readAngle();
        pid.reset();
        nudgeDeg = 0.0;
        pid.setTarget(angleDeg);
        mode = Mode.HOLDING;
    }

    /** Motor off now. If update() is called again it holds where it stopped. */
    public void stop() {
        readAngle();
        pid.clearMotion();
        pid.setTarget(angleDeg);
        changeMode(Mode.HOLDING);
        if (power != null) power.stop();
    }

    /** Commands cannot get the turret out of FAULT. */
    private void changeMode(Mode next) {
        if (mode != Mode.FAULT) mode = next;
    }

    private void readAngle() {
        if (motor == null) return;
        int ticks = motor.getCurrentPosition();
        if (HubReconnect.isLost()) return; // that was not a real reading: keep the last angle
        double newAngle = (ticks - zeroTicks) / Config.Turret.TICKS_PER_DEGREE;
        if (reconnects != HubReconnect.count()) {
            reconnects = HubReconnect.count();
            if (Math.abs(ticks) < RESTARTED_WITHIN_DEG * Config.Turret.TICKS_PER_DEGREE
                    && Math.abs(newAngle - angleDeg) > RESTARTED_JUMP_DEG) {
                zeroTicks = ticks - (int) Math.round(angleDeg * Config.Turret.TICKS_PER_DEGREE);
                newAngle = angleDeg;
            }
        }
        angleDeg = newAngle;
    }

    public boolean isAvailable() { return motor != null; }

    public Mode mode() { return mode; }

    /** The angle at the last update(). */
    public double angleDeg() { return angleDeg; }

    public double targetDeg() { return pid.targetDeg(); }

    /** Pointing at the target. False if there is no motor, a fault, or the target is out of reach. */
    public boolean onTarget() { return motor != null && pid.onTarget(angleDeg); }

    public boolean targetReachable() { return pid.targetReachable(); }

    /** "" if fine. */
    public String fault() {
        return motor == null ? "TURRET NOT FOUND: " + Config.Names.TURRET : pid.fault();
    }

    private static double now() { return System.nanoTime() / 1e9; }
}
