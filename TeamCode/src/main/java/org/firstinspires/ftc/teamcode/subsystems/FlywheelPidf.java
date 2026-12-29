package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.Config;

/**
 * Holds the flywheels at their target speed. Works out one motor power from the lower encoder.
 *
 * F gives the power that should hold the target. P adds more when the wheel is slow and less when
 * it is fast. I slowly fixes what is left, such as a low battery. D is normally 0.
 *
 * The numbers use the REV hub's units, the same as Flywheel Auto Tune prints: 32767 is full power
 * and speeds are in encoder ticks per second.
 */
public final class FlywheelPidf {
    static final double FULL_POWER = 32767.0;
    /** Most power I may add or take away. */
    static final double MAX_I_POWER = 0.25;
    /** I is counted once per this many seconds, so a slow loop does not change it. */
    static final double I_STEP_S = 0.01;
    /** After a gap this long between loops, skip I and D once. */
    static final double MAX_GAP_S = 0.25;

    private double iPower;
    private double lastSpeed;
    private double lastTimeS = Double.NaN;

    /** Forgets everything. Call when the flywheels are switched on or off. */
    public void reset() {
        iPower = 0.0;
        lastTimeS = Double.NaN;
    }

    /** At full power there is nothing to work out. Keeps I, so it is right again after a shot. */
    public void pause() {
        lastTimeS = Double.NaN;
    }

    /** TeleOp: uses the numbers in Config. */
    double update(double targetRpm, double rpm, double nowS) {
        return update(targetRpm, rpm, nowS, Config.Flywheel.LOWER_P, Config.Flywheel.LOWER_I,
                Config.Flywheel.LOWER_D, Config.Flywheel.LOWER_F);
    }

    /** Call once per loop while holding. Returns the power, 0 to 1: it never brakes the wheels. */
    public double update(double targetRpm, double rpm, double nowS,
                         double p, double i, double d, double f) {
        double target = FlywheelMath.rpmToTicksPerS(targetRpm);
        double speed = FlywheelMath.rpmToTicksPerS(rpm);
        double error = target - speed;
        double dt = nowS - lastTimeS;
        boolean haveLast = dt > 0.0 && dt <= MAX_GAP_S; // false on the first call too (dt is NaN)

        double power = (f * target + p * error) / FULL_POWER;
        if (haveLast) {
            power -= d * (speed - lastSpeed) / FULL_POWER;
            // Do not build up I while the motor is already at 0 or full power.
            boolean room = error > 0.0 ? power + iPower < 1.0 : power + iPower > 0.0;
            if (room) iPower += i * error * (dt / I_STEP_S) / FULL_POWER;
        }
        iPower = Double.isFinite(iPower)
                ? Math.max(-MAX_I_POWER, Math.min(MAX_I_POWER, iPower)) : 0.0;
        lastSpeed = speed;
        lastTimeS = nowS;

        power += iPower;
        return Double.isFinite(power) ? FlywheelMath.clampPower(power) : 0.0;
    }
}
