package org.firstinspires.ftc.teamcode.aim;

/**
 * Backup aiming without a position: keeps the turret pointing the same way on the field while the
 * robot turns. It cannot know that the robot has driven somewhere else.
 *
 * Degrees, positive = counter-clockwise (left).
 */
public final class HeadingLock {
    /** How much of each new turn-rate reading to use. Smooths the steps between IMU readings. */
    private static final double SMOOTHING = 0.3;
    private static final double MAX_GAP_S = 0.25;

    private boolean locked;
    private double fieldDeg;
    private double lastHeading;
    private double lastTimeS;
    private double turnRate;

    public boolean isLocked() { return locked; }

    public void clear() { locked = false; }

    /** From now on, keep pointing where turretDeg points at this robot heading. */
    public void lock(double headingDeg, double turretDeg, double nowS) {
        fieldDeg = headingDeg + turretDeg;
        lastHeading = headingDeg;
        lastTimeS = nowS;
        turnRate = 0.0;
        locked = true;
    }

    /** Call once per loop with the robot's heading. */
    public void update(double headingDeg, double nowS) {
        double dt = nowS - lastTimeS;
        if (dt <= 0.0) return;
        double rate = AimMath.wrapDeg(headingDeg - lastHeading) / dt;
        turnRate = dt > MAX_GAP_S ? 0.0 : turnRate + SMOOTHING * (rate - turnRate);
        lastHeading = headingDeg;
        lastTimeS = nowS;
    }

    /** Turret angle that points the locked way. */
    public double turretDeg() { return AimMath.wrapDeg(fieldDeg - lastHeading); }

    /** How fast that angle is changing: the opposite of the robot's turn. */
    public double turretRateDegPerS() { return -turnRate; }
}
