
package org.firstinspires.ftc.teamcode.aim;

public final class AimMath {

    private AimMath() { }

    public static double wrapDeg(double deg) {
        double a = deg % 360.0;
        if (a <= -180.0) a += 360.0;
        if (a > 180.0) a -= 360.0;
        return a;
    }

    public static double turretX(
            double x,
            double headingRad,
            double forwardOffset
    ) {
        return x + forwardOffset * Math.cos(headingRad);
    }

    public static double turretY(
            double y,
            double headingRad,
            double forwardOffset
    ) {
        return y + forwardOffset * Math.sin(headingRad);
    }

    public static double angleToTargetDeg(
            double x,
            double y,
            double headingRad,
            double forwardOffset,
            double tx,
            double ty
    ) {
        double turretX = turretX(x, headingRad, forwardOffset);
        double turretY = turretY(y, headingRad, forwardOffset);

        return wrapDeg(
                Math.toDegrees(
                        Math.atan2(ty - turretY, tx - turretX)
                                - headingRad
                )
        );
    }

    public static double distanceToTarget(
            double x,
            double y,
            double headingRad,
            double forwardOffset,
            double tx,
            double ty
    ) {
        double turretX = turretX(x, headingRad, forwardOffset);
        double turretY = turretY(y, headingRad, forwardOffset);

        return Math.hypot(
                tx - turretX,
                ty - turretY
        );
    }

    public static double targetRateDegPerS(
            double x,
            double y,
            double headingRad,
            double vx,
            double vy,
            double omegaRadPerS,
            double forwardOffset,
            double tx,
            double ty
    ) {
        double turretX = turretX(x, headingRad, forwardOffset);
        double turretY = turretY(y, headingRad, forwardOffset);

        double turretVx =
                vx - omegaRadPerS * forwardOffset
                        * Math.sin(headingRad);

        double turretVy =
                vy + omegaRadPerS * forwardOffset
                        * Math.cos(headingRad);

        double rx = tx - turretX;
        double ry = ty - turretY;

        double r2 = rx * rx + ry * ry;

        double bearingRate = r2 < 1.0
                ? 0.0
                : (ry * turretVx - rx * turretVy) / r2;

        return Math.toDegrees(bearingRate - omegaRadPerS);
    }

    public static double chooseTurretAngle(
            double wantedDeg,
            double currentDeg,
            double minDeg,
            double maxDeg
    ) {
        return choose(wantedDeg, currentDeg, minDeg, maxDeg, 0.0);
    }

    public static double chooseWithMargin(
            double wantedDeg,
            double lastTargetDeg,
            double minDeg,
            double maxDeg,
            double marginDeg
    ) {
        return choose(wantedDeg, lastTargetDeg, minDeg, maxDeg, marginDeg);
    }

    private static double choose(
            double wantedDeg,
            double fromDeg,
            double minDeg,
            double maxDeg,
            double marginDeg
    ) {
        double lo = Math.min(minDeg, maxDeg);
        double hi = Math.max(minDeg, maxDeg);

        double nearest = fromDeg + wrapDeg(wantedDeg - fromDeg);

        double smallestMiss = Double.POSITIVE_INFINITY;

        for (int turn = -1; turn <= 1; turn++) {
            double angle = nearest + 360.0 * turn;

            smallestMiss = Math.min(
                    smallestMiss,
                    Math.abs(angle - clamp(angle, lo, hi))
            );
        }

        double best = Double.NaN;
        double bestTravel = Double.POSITIVE_INFINITY;

        for (int turn = -1; turn <= 1; turn++) {
            double angle = nearest + 360.0 * turn;
            double inside = clamp(angle, lo, hi);
            double travel = Math.abs(inside - fromDeg);

            if (Math.abs(angle - inside)
                    <= smallestMiss + marginDeg + 1e-9
                    && travel < bestTravel) {

                best = inside;
                bestTravel = travel;
            }
        }

        return best;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
