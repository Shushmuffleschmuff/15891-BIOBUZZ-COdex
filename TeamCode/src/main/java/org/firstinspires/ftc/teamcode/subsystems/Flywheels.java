package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.config.Config;

/**
 * Lower and upper flywheels. Full power gets each wheel close to its target RPM, then the hub's
 * own velocity PIDF holds it there. FlywheelControl decides which of the two is in use.
 * Call update() once per loop. If one motor is missing the other still works.
 */
public class Flywheels {
    private final Wheel lower;
    private final Wheel upper;
    private boolean on;
    private boolean stopNeedsRepeat;
    private double stoppedAtS;
    private int reconnects = HubReconnect.count();

    public Flywheels(HardwareMap map) {
        this(Hardware.find(map, DcMotorEx.class,
                        Config.Names.LOWER_SHOOTER, Config.Names.OLD_LOWER_SHOOTER),
                Hardware.find(map, DcMotorEx.class,
                        Config.Names.UPPER_SHOOTER, Config.Names.OLD_UPPER_SHOOTER));
    }

    Flywheels(DcMotorEx lowerMotor, DcMotorEx upperMotor) {
        lower = lowerMotor == null ? null
                : new Wheel(lowerMotor, Config.Names.LOWER_SHOOTER_DIRECTION);
        upper = upperMotor == null ? null
                : new Wheel(upperMotor, Config.Names.UPPER_SHOOTER_DIRECTION);
        applyPidf();
    }

    public void start() { start(secondsNow()); }

    void start(double nowS) {
        on = true;
        applyPidf();
        run(nowS);
    }

    /** Cuts power and lets the wheels coast down. Always sent to the motors. */
    public void stop() {
        on = false;
        stopNeedsRepeat = true;
        stoppedAtS = Double.NaN;
        if (lower != null) lower.stop();
        if (upper != null) upper.stop();
    }

    public void toggle() {
        if (on) stop(); else start();
    }

    /** Reads each speed once, then applies the live Config values. */
    public void update() { update(secondsNow()); }

    void update(double nowS) {
        if (lower != null) lower.readSpeed();
        if (upper != null) upper.readSpeed();
        boolean reconnected = reconnects != HubReconnect.count();
        reconnects = HubReconnect.count();
        if (reconnected) forgetPidf();
        applyPidf();
        // A lost hub reads 0 RPM, which would look like a wheel that is not turning.
        if (on && !HubReconnect.isLost()) run(nowS);
        if (reconnected) sendAgain();
        if (!on) stopAgain(nowS);
    }

    public boolean isOn() { return on; }

    /**
     * True when every working wheel is near its target, as of the last update(). A missing or
     * faulted wheel is ignored, but at least one must work.
     */
    public boolean atSpeed() {
        boolean lowerWorks = lower != null && lower.state() != FlywheelControl.State.FAULT;
        boolean upperWorks = upper != null && upper.state() != FlywheelControl.State.FAULT;
        if (!on || !(lowerWorks || upperWorks)) return false;

        double within = Config.Flywheel.READY_WITHIN_RPM;
        return (!lowerWorks || FlywheelMath.atSpeed(lower.rpm, Config.Flywheel.LOWER_RPM, within))
                && (!upperWorks
                || FlywheelMath.atSpeed(upper.rpm, Config.Flywheel.UPPER_RPM, within));
    }

    /** Measured speeds from the last update(). 0 if the motor is missing. */
    public double lowerRpm() { return lower == null ? 0.0 : lower.rpm; }
    public double upperRpm() { return upper == null ? 0.0 : upper.rpm; }

    /** OFF if the motor is missing. */
    public FlywheelControl.State lowerState() {
        return lower == null ? FlywheelControl.State.OFF : lower.state();
    }

    public FlywheelControl.State upperState() {
        return upper == null ? FlywheelControl.State.OFF : upper.state();
    }

    /** What is wrong and with which wheel, or "" if both are fine. */
    public String fault() {
        String lowerFault = fault(lower, "LOWER SHOOTER NOT FOUND",
                "LOWER SHOOTER not turning (encoder dead or reversed, or jammed)");
        String upperFault = fault(upper, "UPPER SHOOTER NOT FOUND",
                "UPPER SHOOTER not turning (encoder dead or reversed, or jammed)");
        if (lowerFault.isEmpty()) return upperFault;
        if (upperFault.isEmpty()) return lowerFault;
        return lowerFault + ", " + upperFault;
    }

    private static String fault(Wheel wheel, String missing, String notTurning) {
        if (wheel == null) return missing;
        return wheel.state() == FlywheelControl.State.FAULT ? notTurning : "";
    }

    /** True if at least one flywheel motor was found. */
    public boolean isAvailable() { return lower != null || upper != null; }

    private static double secondsNow() { return System.nanoTime() / 1e9; }

    /** Sends the stop once more a little later, in case the first one was lost. */
    private void stopAgain(double nowS) {
        if (!stopNeedsRepeat) return;
        if (Double.isNaN(stoppedAtS)) stoppedAtS = nowS;
        if (nowS - stoppedAtS < HubReconnect.SDK_IGNORES_REPEATS_S) return;
        stopNeedsRepeat = false;
        sendAgain();
    }

    private void forgetPidf() {
        if (lower != null) lower.sentP = Double.NaN;
        if (upper != null) upper.sentP = Double.NaN;
    }

    private void sendAgain() {
        if (lower != null) lower.enter(lower.state(), Config.Flywheel.LOWER_RPM);
        if (upper != null) upper.enter(upper.state(), Config.Flywheel.UPPER_RPM);
    }

    private void applyPidf() {
        if (lower != null) {
            lower.applyPidf(Config.Flywheel.LOWER_P, Config.Flywheel.LOWER_I,
                    Config.Flywheel.LOWER_D, Config.Flywheel.LOWER_F);
        }
        if (upper != null) {
            upper.applyPidf(Config.Flywheel.UPPER_P, Config.Flywheel.UPPER_I,
                    Config.Flywheel.UPPER_D, Config.Flywheel.UPPER_F);
        }
    }

    private void run(double nowS) {
        if (lower != null) lower.run(Config.Flywheel.LOWER_RPM, nowS);
        if (upper != null) upper.run(Config.Flywheel.UPPER_RPM, nowS);
    }

    /** One motor, remembering what it was last sent so nothing is sent twice. */
    private static final class Wheel {
        private final DcMotorEx motor;
        private final FlywheelControl control = new FlywheelControl();
        private double sentRpm;
        private double sentP = Double.NaN; // never equal, so the first PIDF is always sent
        private double sentI;
        private double sentD;
        private double sentF;
        private double rpm;

        Wheel(DcMotorEx motor, DcMotorSimple.Direction direction) {
            this.motor = motor;
            motor.setDirection(direction);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            coast();
        }

        FlywheelControl.State state() { return control.state(); }

        void readSpeed() { rpm = FlywheelMath.ticksPerSToRpm(motor.getVelocity()); }

        void applyPidf(double p, double i, double d, double f) {
            if (p == sentP && i == sentI && d == sentD && f == sentF) return;
            motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(p, i, d, f));
            sentP = p;
            sentI = i;
            sentD = d;
            sentF = f;
        }

        void run(double targetRpm, double nowS) {
            FlywheelControl.State before = control.state();
            FlywheelControl.State now = control.update(true, targetRpm, rpm, nowS,
                    Config.Flywheel.FULL_POWER_BELOW_RPM, Config.Flywheel.FULL_POWER_ENDS_RPM);
            if (now != before) {
                enter(now, targetRpm);
            } else if (now == FlywheelControl.State.HOLDING
                    && Double.compare(targetRpm, sentRpm) != 0) {
                sendTarget(targetRpm);
            }
        }

        void stop() {
            control.update(false, 0.0, rpm, 0.0, 0.0, 0.0);
            coast();
        }

        /** The only place the motor mode changes while running. */
        private void enter(FlywheelControl.State state, double targetRpm) {
            switch (state) {
                case FULL_POWER:
                    motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    motor.setPower(1.0);
                    break;
                case HOLDING:
                    motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    sendTarget(targetRpm);
                    break;
                default: // OFF, FAULT
                    coast();
                    break;
            }
        }

        private void sendTarget(double targetRpm) {
            motor.setVelocity(FlywheelMath.rpmToTicksPerS(Math.max(0.0, targetRpm)));
            sentRpm = targetRpm;
        }

        /** In RUN_USING_ENCODER zero power means "hold 0 RPM", which brakes. So change mode. */
        private void coast() {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setPower(0.0);
        }
    }
}
