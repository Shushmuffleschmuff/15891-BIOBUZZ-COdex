package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.Config;

public class Flywheels {

    private final DcMotorEx lower;
    private final DcMotor upper;

    private final FlywheelControl control = new FlywheelControl();

    private boolean on;
    private double rpm;

    private double integral;
    private double previousError;
    private double previousTime;

    private static final double MAX_INTEGRAL = 1.0;

    public Flywheels(HardwareMap map) {

        lower = Hardware.find(
                map,
                DcMotorEx.class,
                Config.Names.LOWER_SHOOTER,
                Config.Names.OLD_LOWER_SHOOTER
        );

        upper = Hardware.find(
                map,
                DcMotor.class,
                Config.Names.UPPER_SHOOTER,
                Config.Names.OLD_UPPER_SHOOTER
        );

        if (lower != null) {
            lower.setDirection(
                    Config.Names.LOWER_SHOOTER_DIRECTION
            );

            lower.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.FLOAT
            );

            lower.setMode(
                    DcMotor.RunMode.RUN_WITHOUT_ENCODER
            );
        }

        if (upper != null) {
            upper.setDirection(
                    Config.Names.UPPER_SHOOTER_DIRECTION
            );

            upper.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.FLOAT
            );

            upper.setMode(
                    DcMotor.RunMode.RUN_WITHOUT_ENCODER
            );
        }
    }

    public void start() {
        on = true;
        resetPID();
    }

    public void stop() {
        on = false;

        control.update(
                false, 0, rpm, 0, 0, 0
        );

        resetPID();
        setSharedPower(0);
    }

    public void toggle() {
        if (on) {
            stop();
        } else {
            start();
        }
    }

    public void update() {

        double now = System.nanoTime() / 1e9;

        if (lower != null) {
            rpm = FlywheelMath.ticksPerSToRpm(
                    lower.getVelocity()
            );
        }

        if (!on) {
            setSharedPower(0);
            return;
        }

        if (lower == null || upper == null) {
            setSharedPower(0);
            return;
        }

        FlywheelControl.State previous = control.state();

        FlywheelControl.State state = control.update(
                true,
                Config.Flywheel.LOWER_RPM,
                rpm,
                now,
                Config.Flywheel.FULL_POWER_BELOW_RPM,
                Config.Flywheel.FULL_POWER_ENDS_RPM
        );

        double power;

        switch (state) {

            case FULL_POWER:

                power = 1.0;
                resetPID();
                break;

            case HOLDING:

                power = calculatePID(
                        Config.Flywheel.LOWER_RPM,
                        rpm,
                        now
                );
                break;

            default:

                power = 0.0;
                resetPID();
                break;
        }

        setSharedPower(power);
    }

    private double calculatePID(
            double target,
            double measured,
            double now
    ) {

        double dt = previousTime == 0
                ? 0.02
                : Math.max(0.001, Math.min(0.1, now - previousTime));

        double error = target - measured;

        integral += error * dt;

        integral = Math.max(
                -MAX_INTEGRAL,
                Math.min(MAX_INTEGRAL, integral)
        );

        double derivative = (error - previousError) / dt;

        double output =
                Config.Flywheel.LOWER_P * error
                        + Config.Flywheel.LOWER_I * integral
                        + Config.Flywheel.LOWER_D * derivative;

        previousError = error;
        previousTime = now;

        return FlywheelMath.clampPower(output);
    }

    private void resetPID() {
        integral = 0;
        previousError = 0;
        previousTime = 0;
    }

    /**
     * Both motors receive exactly the same power.
     */
    private void setSharedPower(double power) {

        power = FlywheelMath.clampPower(power);

        if (lower != null) {
            lower.setPower(power);
        }

        if (upper != null) {
            upper.setPower(power);
        }
    }

    public boolean isOn() {
        return on;
    }

    public double lowerRpm() {
        return rpm;
    }

    public double upperRpm() {
        // Upper motor has no encoder.
        return 0;
    }

    public boolean atSpeed() {

        return on
                && lower != null
                && upper != null
                && control.state() == FlywheelControl.State.HOLDING
                && FlywheelMath.atSpeed(
                rpm,
                Config.Flywheel.LOWER_RPM,
                Config.Flywheel.READY_WITHIN_RPM
        );
    }

    public FlywheelControl.State lowerState() {
        return lower == null
                ? FlywheelControl.State.OFF
                : control.state();
    }

    public FlywheelControl.State upperState() {
        return upper == null
                ? FlywheelControl.State.OFF
                : control.state();
    }

    public boolean isAvailable() {
        return lower != null && upper != null;
    }

    public String fault() {

        if (lower == null) {
            return "LOWER SHOOTER NOT FOUND";
        }

        if (upper == null) {
            return "UPPER SHOOTER NOT FOUND";
        }

        if (control.state() == FlywheelControl.State.FAULT) {
            return "LOWER SHOOTER NOT TURNING";
        }

        return "";
    }
}