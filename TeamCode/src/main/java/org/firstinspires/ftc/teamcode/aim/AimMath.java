package org.firstinspires.ftc.teamcode.aim;

/** Aiming maths. Turret angles: 0 = robot front, positive = counter-clockwise from above. */
public final class AimMath {
    private AimMath() { }

    /** Wraps degrees to (-180, 180]. */
    public static double wrapDeg(double deg) {
        double a = deg % 360.0;
        if (a <= -180.0) a += 360.0;
        if (a > 180.0) a -= 360.0;
        return a;
    }

    /** Turret angle that points at (tx, ty), wrapped to (-180, 180]. */
    public static double angleToTargetDeg(double x, double y, double headingRad, double tx, double ty) {
        return wrapDeg(Math.toDegrees(Math.atan2(ty - y, tx - x) - headingRad));
    }

    /**
     * Picks which version of the wanted angle (itself, or a full turn either way) to use: one inside
     * the limits and nearest to currentDeg. If none is inside, returns the limit closest to it.
     */
    public static double chooseTurretAngle(double wantedDeg, double currentDeg, double minDeg, double maxDeg) {
        return choose(wantedDeg, currentDeg, minDeg, maxDeg, 0.0);
    }

    /**
     * Same, but stays on the side it is already on until that is worse by more than marginDeg.
     * Without this, a target straight behind makes the turret swing a full turn back and forth.
     */
    public static double chooseWithMargin(double wantedDeg, double lastTargetDeg, double minDeg,
                                          double maxDeg, double marginDeg) {
        return choose(wantedDeg, lastTargetDeg, minDeg, maxDeg, marginDeg);
    }

    private static double choose(double wantedDeg, double fromDeg, double minDeg, double maxDeg, double marginDeg) {
        double lo = Math.min(minDeg, maxDeg);
        double hi = Math.max(minDeg, maxDeg);
        double nearest = fromDeg + wrapDeg(wantedDeg - fromDeg); // the version nearest to fromDeg

        double smallestMiss = Double.POSITIVE_INFINITY;
        for (int turn = -1; turn <= 1; turn++) {
            double angle = nearest + 360.0 * turn;
            smallestMiss = Math.min(smallestMiss, Math.abs(angle - clamp(angle, lo, hi)));
        }
        double best = Double.NaN;
        double bestTravel = Double.POSITIVE_INFINITY;
        for (int turn = -1; turn <= 1; turn++) {
            double angle = nearest + 360.0 * turn;
            double inside = clamp(angle, lo, hi);
            double travel = Math.abs(inside - fromDeg);
            if (Math.abs(angle - inside) <= smallestMiss + marginDeg + 1e-9 && travel < bestTravel) {
                best = inside;
                bestTravel = travel;
            }
        }
        return best;
    }

    /**
     * How fast the turret angle to the target is changing, degrees/second. Driving past the target
     * moves its bearing, and turning the robot moves the turret with it.
     * vx, vy: field velocity, in/s. omega: robot turn rate, counter-clockwise positive.
     */
    public static double targetRateDegPerS(double x, double y, double vx, double vy, double omegaRadPerS,
                                           double tx, double ty) {
        double rx = tx - x;
        double ry = ty - y;
        double r2 = rx * rx + ry * ry;
        double bearingRate = r2 < 1.0 ? 0.0 : (ry * vx - rx * vy) / r2; // no bearing on top of the target
        return Math.toDegrees(bearingRate - omegaRadPerS);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
