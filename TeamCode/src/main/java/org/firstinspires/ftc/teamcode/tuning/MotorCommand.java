package org.firstinspires.ftc.teamcode.tuning;

/** What the tuner wants the motor to do right now. Power and speed are never negative. */
public final class MotorCommand {
    public enum Kind {
        /** No power, wheel coasts. */
        OFF,
        /** Fixed power, no speed control. */
        POWER,
        /** Hold a speed using the gains. SharedPower works out the power. */
        HOLD_SPEED
    }

    /** P, I, D, F in the REV hub's units, the same as Config.Flywheel. */
    public static final class Gains {
        public final double p, i, d, f;

        public Gains(double p, double i, double d, double f) {
            this.p = p;
            this.i = i;
            this.d = d;
            this.f = f;
        }
    }

    public static final MotorCommand OFF = new MotorCommand(Kind.OFF, 0, 0, null);
    public static final MotorCommand FULL_POWER = new MotorCommand(Kind.POWER, 1, 0, null);

    public final Kind kind;
    public final double power;
    public final double rpm;
    /** Only set for HOLD_SPEED. */
    public final Gains gains;

    private MotorCommand(Kind kind, double power, double rpm, Gains gains) {
        this.kind = kind;
        this.power = power;
        this.rpm = rpm;
        this.gains = gains;
    }

    public static MotorCommand holdSpeed(double rpm, Gains gains) {
        return new MotorCommand(Kind.HOLD_SPEED, 0, Math.max(0, rpm), gains);
    }

    /** True if this command sends power to the motor. */
    public boolean powered() {
        return kind != Kind.OFF;
    }
}
