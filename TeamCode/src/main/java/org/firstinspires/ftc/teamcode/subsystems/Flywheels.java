package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.Config;

/**
 * Two motors turning one flywheel. Only the lower motor has an encoder, and both always get the
 * same power. Full power gets the flywheel close to LOWER_RPM, then FlywheelPidf holds it there.
 * FlywheelControl decides which of the two is in use. Call update() once per loop.
 */
public class Flywheels {

    private final DcMotorEx lower;
    private final DcMotor upper;
    private final LiveMotor lowerPower;
    private final LiveMotor upperPower;

    private final FlywheelControl control = new FlywheelControl();
    private final FlywheelPidf pidf = new FlywheelPidf();

    private boolean on;
    private double rpm;

    public Flywheels(HardwareMap map) {
        this(
                Hardware.find(
                        map,
                        DcMotorEx.class,
                        Config.Names.LOWER_SHOOTER,
                        Config.Names.OLD_LOWER_SHOOTER
                ),
                Hardware.find(
                        map,
                        DcMotor.class,
                        Config.Names.UPPER_SHOOTER,
                        Config.Names.OLD_UPPER_SHOOTER
                )
        );
    }

    Flywheels(DcMotorEx lowerMotor, DcMotor upperMotor) {

        lower = lowerMotor;
        upper = upperMotor;
        lowerPower = lower == null ? null : new LiveMotor(lower);
        upperPower = upper == null ? null : new LiveMotor(upper);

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
        pidf.reset();
    }

    public void stop() {
        on = false;

        control.update(
                false, 0, rpm, 0, 0, 0
        );

        pidf.reset();

        // Always sent, even if the motors should already be stopped.
        if (lowerPower != null) lowerPower.stop();
        if (upperPower != null) upperPower.stop();
    }

    public void toggle() {
        if (on) {
            stop();
        } else {
            start();
        }
    }

    public void update() {
        update(System.nanoTime() / 1e9);
    }

    void update(double now) {

        // A hub that is not answering reads 0 RPM. Do not believe that.
        if (HubReconnect.isLost()) return;

        if (lower != null) {
            rpm = FlywheelMath.ticksPerSToRpm(
                    lower.getVelocity()
            );
        }

        if (!on) {
            setSharedPower(0, now);
            return;
        }

        if (lower == null || upper == null) {
            setSharedPower(0, now);
            return;
        }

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
                pidf.pause();
                break;

            case HOLDING:

                power = pidf.update(
                        Config.Flywheel.LOWER_RPM,
                        rpm,
                        now
                );
                break;

            default:

                power = 0.0;
                pidf.reset();
                break;
        }

        setSharedPower(power, now);
    }

    /**
     * Both motors receive exactly the same power.
     */
    private void setSharedPower(double power, double now) {

        if (lowerPower != null) {
            lowerPower.setPower(power, now);
        }

        if (upperPower != null) {
            upperPower.setPower(power, now);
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
