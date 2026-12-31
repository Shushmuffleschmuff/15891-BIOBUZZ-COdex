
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

    // Dynamic turn reduction based on turret velocity.
    private static final double MIN_REDUCTION_TICKS = 0.0;
    private static final double MAX_REDUCTION_TICKS = 20.0;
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

    // Reverses the aiming direction by 180 degrees.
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

    /**
     * Toggle between normal and 180-degree reversed aiming.
     */
    public void toggleAimDirection() {
        aimFlipped = !aimFlipped;
    }

    public boolean isAimFlipped() {
        return aimFlipped;
    }

    /**
     * Point at a field position.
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

        double angle = AimMath.angleToTargetDeg(
                x, y, headingRad,
                targetX, targetY
        );

        double rate = AimMath.targetRateDegPerS(
                x, y, vx, vy,
                omegaRadPerS,
                targetX, targetY
        );

        aimAtAngle(angle, rate);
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

        // Apply normal aiming offset and manual nudge.
        adjustedAngle += Config.Turret.AIM_OFFSET_DEG + nudgeDeg;

        // Find the shortest direction to the target.
        double turnDelta = AimMath.wrapDeg(
                adjustedAngle - angleDeg
        );

        // Convert movement into encoder ticks.
        double turnTicks =
                turnDelta * Config.Turret.TICKS_PER_DEGREE;

        // Read current turret velocity in degrees per second.
        double velocityDegPerS =
                motor.getVelocity()
                        / Config.Turret.TICKS_PER_DEGREE;

        // Calculate dynamic reduction from turret speed.
        double reductionTicks = getDynamicReductionTicks(
                velocityDegPerS
        );

        // Reduce commanded movement in the direction of travel.
        if (Math.abs(turnTicks) > reductionTicks) {
            turnTicks -= Math.copySign(
                    reductionTicks,
                    turnTicks
            );
        } else {
            turnTicks = 0.0;
        }

        // Convert reduced movement back into degrees.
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

    /**
     * Calculate reduction based on turret velocity.
     */
    private double getDynamicReductionTicks(double velocityDegPerS) {

        double speed = Math.abs(velocityDegPerS);

        double ratio = Math.min(
                1.0,
                speed / MAX_REDUCTION_VELOCITY_DEG_PER_S
        );

        return MIN_REDUCTION_TICKS
                + ratio * (MAX_REDUCTION_TICKS - MIN_REDUCTION_TICKS);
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

    /**
     * Call once per loop.
     */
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
