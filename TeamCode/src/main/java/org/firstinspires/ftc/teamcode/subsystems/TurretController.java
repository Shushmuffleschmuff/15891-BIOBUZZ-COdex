package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.Config;

/**
 * Encoder-feedback turret controller.
 *
 * The encoder is on the motor side of a 4:1 reduction: four motor output-shaft
 * revolutions produce one turret revolution. Angles are measured relative to
 * the encoder position when this controller is constructed. Thus the available
 * software range is 0..360 degrees from the startup reference.
 *
 * Encoder scaling is configured for the goBILDA Yellow Jacket 312 RPM motor
 * (537.7 ticks per gearbox output-shaft revolution). Manual jogging remains
 * disabled in Config until motor direction and mechanical travel are verified.
 */
public class TurretController {
    private final DcMotorEx motor;
    private final int startupEncoderTicks;

    private double targetDegrees = 0.0;
    private double integral;
    private double previousError;
    private long previousTimeNanos;

    public TurretController(HardwareMap hardwareMap) {
        motor = hardwareMap.tryGet(DcMotorEx.class, Config.TURRET);
        if (motor != null) {
            motor.setDirection(Config.TURRET_DIRECTION);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            motor.setPower(0.0);
            startupEncoderTicks = motor.getCurrentPosition();
        } else {
            startupEncoderTicks = 0;
        }
        previousTimeNanos = System.nanoTime();
    }

    /** Call once per OpMode loop. manualStick is normally gamepad2.right_stick_x. */
    public void update(double manualStick) {
        if (motor == null) return;

        // Do not move the turret if the motor's encoder scale is unavailable.
        if (!isAngleConfigured()) {
            motor.setPower(0.0);
            return;
        }

        long now = System.nanoTime();
        double dt = (now - previousTimeNanos) / 1_000_000_000.0;
        previousTimeNanos = now;
        dt = clip(dt, 0.001, 0.05);

        if (Config.TURRET_MANUAL_CONTROL_ENABLED && Math.abs(manualStick) > 0.05) {
            targetDegrees += manualStick * Config.TURRET_MANUAL_DEGREES_PER_SECOND * dt;
            targetDegrees = clip(targetDegrees, 0.0, Config.TURRET_MAX_ROTATION_DEGREES);
        }

        double error = targetDegrees - getCurrentPositionDegrees();
        if (Math.abs(error) <= Config.TURRET_TOLERANCE_DEGREES) {
            integral = 0.0;
            previousError = error;
            motor.setPower(0.0);
            return;
        }

        integral = clip(integral + error * dt, -100.0, 100.0);
        double derivative = (error - previousError) / dt;
        previousError = error;

        double output = Config.TURRET_KP * error
                + Config.TURRET_KI * integral
                + Config.TURRET_KD * derivative
                + Config.TURRET_KF * Math.signum(error);
        motor.setPower(clip(output, -Config.TURRET_MAX_POWER, Config.TURRET_MAX_POWER));
    }

    /** Request an angle between 0 and 360 degrees from the startup reference. */
    public void setTargetDegrees(double degrees) {
        if (!isAngleConfigured()) return;
        targetDegrees = clip(degrees, 0.0, Config.TURRET_MAX_ROTATION_DEGREES);
        integral = 0.0;
    }

    /** Hold the present encoder angle as the new target. */
    public void holdCurrentPosition() {
        if (!isAngleConfigured()) {
            stop();
            return;
        }
        targetDegrees = getCurrentPositionDegrees();
        integral = 0.0;
        previousError = 0.0;
        motor.setPower(0.0);
    }

    /** Turret degrees from startup; returns NaN until encoder CPR is configured. */
    public double getCurrentPositionDegrees() {
        if (!isAngleConfigured()) return Double.NaN;
        double turretTicksPerRevolution = Config.TURRET_MOTOR_TICKS_PER_OUTPUT_REV
                * Config.TURRET_GEAR_REDUCTION;
        return (motor.getCurrentPosition() - startupEncoderTicks)
                * Config.TURRET_MAX_ROTATION_DEGREES / turretTicksPerRevolution;
    }

    public double getTargetDegrees() { return targetDegrees; }
    public double getCurrentPositionTicks() { return motor == null ? Double.NaN : motor.getCurrentPosition(); }
    public boolean isAvailable() { return motor != null; }
    public boolean isAngleConfigured() {
        return motor != null && Config.TURRET_MOTOR_TICKS_PER_OUTPUT_REV > 0.0
                && Config.TURRET_GEAR_REDUCTION > 0.0;
    }

    public void stop() {
        if (motor != null) motor.setPower(0.0);
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
