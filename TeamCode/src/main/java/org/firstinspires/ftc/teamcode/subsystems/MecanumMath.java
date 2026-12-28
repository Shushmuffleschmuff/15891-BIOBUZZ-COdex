package org.firstinspires.ftc.teamcode.subsystems;

/** Mecanum wheel mixing. */
final class MecanumMath {
    private MecanumMath() { }

    /** Powers in the order front left, front right, back left, back right. */
    static double[] mix(double strafe, double forward, double turn) {
        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;

        // If any wheel would pass full power, scale them all so the direction stays right.
        double max = Math.max(1.0, Math.max(
                Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        return new double[] {fl / max, fr / max, bl / max, br / max};
    }
}
