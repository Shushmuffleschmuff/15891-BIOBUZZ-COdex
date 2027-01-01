
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.aim.AimMath;
import org.firstinspires.ftc.teamcode.config.Config;

public final class Turret {

    public enum Mode {
        HOLDING, AIMING, FAULT
    }

    private static final double RESTARTED_WITHIN_DEG = 5.0;
    private static final double RESTARTED_JUMP_DEG = 20.0;

    private static final double MIN_REDUCTION_TICKS = 0.0;
    private static final double MAX_REDUCTION_TICKS = 12.0;
    private static final double MAX_REDUCTION_VELOCITY_DEG_PER_S = 180.0;

    private final DcMotorEx motor;
    private final LiveMotor power;
    private final TurretPid pid = new TurretPid();

    private Mode mode = Mode.HOLDING;

    private static Integer zeroTicks;

    private double angleDeg;
    private int reconnects = HubReconnect.count();

    private double nudgeDeg;
    private double aimDeg;

    private boolean aimFlipped = false;

    public Turret(HardwareMap hardwareMap) {
        this(hardwareMap.tryGet(
                DcMotorEx.class,
                Config.Names.TURRET
        ));
    }

    Turret(DcMotorEx turretMotor) {

        motor = turretMotor;
        power = motor == null ? null : new LiveMotor(motor);

        if (motor == null) return;

        motor.setDirection(Config.Names.TURRET_DIRECTION);
        motor.setPower(0.0);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        if (zeroTicks == null) {
            zeroTicks = motor.getCurrentPosition();
        }

        readAngle();

        pid.setTarget(angleDeg);
        aimDeg = angleDeg;
    }

    static void forgetZero() {
        zeroTicks = null;
    }

    public void toggleAimDirection() {
        aimFlipped = !aimFlipped;
    }

    public boolean isAimFlipped() {
        return aimFlipped;
    }

    /**
     * Aim using the actual turret position.
     */
    public void aimAt(
            double x,
            double y,
            double headingRad,
            double vx,
            double vy,
            double omegaRadPerS,
            double targetX,
            double targetY
    ) {

        double offset =
                Config.Turret.TURRET_FORWARD_OFFSET_INCHES;

        double angle = AimMath.angleToTargetDeg(
                x,
                y,
                headingRad,
                offset,
                targetX,
                targetY
        );

        double rate = AimMath.targetRateDegPerS(
                x,
                y,
                headingRad,
                vx,
                vy,
                omegaRadPerS,
                offset,
                targetX,
                targetY
        );

        aimAtAngle(angle, rate);
    }

    /**
     * Calculate distance from the actual turret position.
     */
    public double distanceToTarget(
            double x,
            double y,
            double headingRad,
            double targetX,
            double targetY
    ) {

        return AimMath.distanceToTarget(
                x,
                y,
                headingRad,
                Config.Turret.TURRET_FORWARD_OFFSET_INCHES,
                targetX,
                targetY
        );
    }

    /**
     * Point at an angle from the robot's front.
     */
    public void aimAtAngle(
            double degrees,
            double rateDegPerS
    ) {

        if (!Double.isNaN(degrees)
                && !Double.isInfinite(degrees)) {

            aimDeg = degrees;

        } else {
            return;
        }

        double adjustedAngle = degrees;

        if (aimFlipped) {
            adjustedAngle += 180.0;
        }

        adjustedAngle +=
                Config.Turret.AIM_OFFSET_DEG + nudgeDeg;

        double turnDelta = AimMath.wrapDeg(
                adjustedAngle - angleDeg
        );

        double turnTicks =
                turnDelta * Config.Turret.TICKS_PER_DEGREE;

        double velocityDegPerS =
                motor.getVelocity()
                        / Config.Turret.TICKS_PER_DEGREE;

        double reductionTicks = getDynamicReductionTicks(
                velocityDegPerS
        );

        if (Math.abs(turnTicks) > reductionTicks) {

            turnTicks -= Math.copySign(
                    reductionTicks,
                    turnTicks
            );

        } else {
            turnTicks = 0.0;
        }

        double reducedTarget = AimMath.wrapDeg(
                angleDeg +
                        turnTicks / Config.Turret.TICKS_PER_DEGREE
        );

        pid.aimAt(
                reducedTarget,
                rateDegPerS,
                now()
        );

        changeMode(Mode.AIMING);
    }

    private double getDynamicReductionTicks(
            double velocityDegPerS
    ) {

        double speed = Math.abs(velocityDegPerS);

        double ratio = Math.min(
                1.0,
                speed / MAX_REDUCTION_VELOCITY_DEG_PER_S
        );

        return MIN_REDUCTION_TICKS
                + ratio * (
                MAX_REDUCTION_TICKS - MIN_REDUCTION_TICKS
        );
    }

    public double aimDeg() {
        return aimDeg;
    }

    public void nudge(double degrees) {

        nudgeDeg += degrees;

        if (mode == Mode.HOLDING) {

            pid.setTarget(
                    Math.max(
                            Config.Turret.MIN_DEG,
                            Math.min(
                                    Config.Turret.MAX_DEG,
                                    pid.targetDeg() + degrees
                            )
                    )
            );
        }
    }

    public double nudgeDeg() {
        return nudgeDeg;
    }

    public void hold() {
        pid.hold();
        changeMode(Mode.HOLDING);
    }

    public void update() {

        if (motor == null) return;

        readAngle();

        switch (mode) {

            case HOLDING:
            case AIMING:

                power.setPower(
                        pid.update(angleDeg, now())
                );

                if (!pid.fault().isEmpty()) {
                    mode = Mode.FAULT;
                }

                break;

            case FAULT:

                power.setPower(0.0);
                break;
        }
    }

    public void readAngleOnly() {
        readAngle();
    }

    public void zeroHere() {

        if (motor != null) {
            zeroTicks = motor.getCurrentPosition();
        }

        angleDeg = 0.0;
        nudgeDeg = 0.0;
        aimDeg = 0.0;

        pid.clearMotion();
        pid.setTarget(0.0);

        changeMode(Mode.HOLDING);
    }

    public void resetController() {

        readAngle();

        pid.reset();

        nudgeDeg = 0.0;

        pid.setTarget(angleDeg);

        mode = Mode.HOLDING;
    }

    public void stop() {

        readAngle();

        pid.clearMotion();
        pid.setTarget(angleDeg);

        changeMode(Mode.HOLDING);

        if (power != null) {
            power.stop();
        }
    }

    private void changeMode(Mode next) {

        if (mode != Mode.FAULT) {
            mode = next;
        }
    }

    private void readAngle() {

        if (motor == null) return;

        int ticks = motor.getCurrentPosition();

        if (HubReconnect.isLost()) return;

        double newAngle =
                (ticks - zeroTicks)
                        / Config.Turret.TICKS_PER_DEGREE;

        if (reconnects != HubReconnect.count()) {

            reconnects = HubReconnect.count();

            if (Math.abs(ticks)
                    < RESTARTED_WITHIN_DEG
                    * Config.Turret.TICKS_PER_DEGREE

                    && Math.abs(newAngle - angleDeg)
                    > RESTARTED_JUMP_DEG) {

                zeroTicks = ticks
                        - (int) Math.round(
                        angleDeg
                                * Config.Turret.TICKS_PER_DEGREE
                );

                newAngle = angleDeg;
            }
        }

        angleDeg = newAngle;
    }

    public boolean isAvailable() {
        return motor != null;
    }

    public Mode mode() {
        return mode;
    }

    public double angleDeg() {
        return angleDeg;
    }

    public double targetDeg() {
        return pid.targetDeg();
    }

    public boolean onTarget() {
        return motor != null && pid.onTarget(angleDeg);
    }

    public boolean targetReachable() {
        return pid.targetReachable();
    }

    public String fault() {

        return motor == null
                ? "TURRET NOT FOUND: " + Config.Names.TURRET
                : pid.fault();
    }

    private static double now() {
        return System.nanoTime() / 1e9;
    }
}
