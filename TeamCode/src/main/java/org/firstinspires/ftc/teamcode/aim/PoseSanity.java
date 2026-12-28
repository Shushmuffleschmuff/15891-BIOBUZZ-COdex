package org.firstinspires.ftc.teamcode.aim;

import org.firstinspires.ftc.teamcode.config.Config;

/**
 * Catches a position the robot cannot really have: off the field, or a jump faster than it can
 * drive. The fault stays on until reset(). From team 33950.
 */
public final class PoseSanity {
    /** How far past a wall is still believed, inches. Covers normal odometry drift. */
    public static final double OFF_FIELD_MARGIN_IN = 6.0;
    /** Slack on the distance the robot could have driven since the last check. */
    public static final double JUMP_SPEED_FACTOR = 1.5;
    public static final double JUMP_MARGIN_IN = 3.0;

    private final double maxSpeed;
    private double lastX;
    private double lastY;
    private double lastS;
    private String fault;

    /** maxSpeed: robot top speed, in/s. */
    public PoseSanity(double maxSpeed) {
        this.maxSpeed = maxSpeed;
        reset();
    }

    /** True while the position is believable. NaN returns false but is not remembered as a fault. */
    public boolean check(double x, double y, double nowS) {
        if (!fault.isEmpty()) return false;
        if (!Double.isFinite(x) || !Double.isFinite(y)) return false;
        double limit = Config.Field.WALL_IN + OFF_FIELD_MARGIN_IN;
        if (Math.abs(x) > limit || Math.abs(y) > limit) {
            fault = "OFF FIELD";
        } else if (Double.isFinite(lastX) && nowS > lastS) {
            double moved = Math.hypot(x - lastX, y - lastY);
            double possible = maxSpeed * (nowS - lastS) * JUMP_SPEED_FACTOR + JUMP_MARGIN_IN;
            if (moved > possible) fault = "POSE JUMPED";
        }
        lastX = x;
        lastY = y;
        lastS = nowS;
        return fault.isEmpty();
    }

    /** Trust the position again. Call after the driver resets the pose. */
    public void reset() {
        fault = "";
        lastX = Double.NaN;
        lastY = Double.NaN;
        lastS = Double.NaN;
    }

    /** "" if fine. */
    public String fault() { return fault; }
}
