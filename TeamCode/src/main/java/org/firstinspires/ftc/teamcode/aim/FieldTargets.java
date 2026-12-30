package org.firstinspires.ftc.teamcode.aim;

/**
 * Where to aim, in the field frame described in Config.Field. Geometry from team 33950.
 *
 * Each alliance has its own hive with a north (+Y) and a south (-Y) cell. We aim at the cell on
 * the robot's half of the field, so the driver picks the cell by where they drive.
 */
public final class FieldTargets {
    private FieldTargets() { }

    public enum Cell { NORTH, SOUTH }

    /** Hive pivots are at (-12.75, 0) for RED and (+12.75, 0) for BLUE. */
    public static final double HIVE_X_IN = 12.75;
    /** The cell's open face is 18.528 in from the pivot. We aim at the middle of the cell. */
    public static final double CELL_Y_IN = 18.528 / 2.0;
    /** The robot must be this far past the centre line to switch cells, so the aim does not flicker. */
    public static final double SWITCH_MARGIN_IN = 2.0;

    public static Cell cellForHalf(double robotY, Cell current) {
        if (robotY > SWITCH_MARGIN_IN) return Cell.NORTH;
        if (robotY < -SWITCH_MARGIN_IN) return Cell.SOUTH;
        return current;
    }

    /** {x, y} in inches of a cell of the alliance's own hive. */
    public static double[] cellAimPoint(Alliance alliance, Cell cell) {
        double x = alliance == Alliance.RED ? -HIVE_X_IN : HIVE_X_IN;
        double y = cell == Cell.NORTH ? CELL_Y_IN : -CELL_Y_IN;
        return new double[] {x, y};
    }

    /** Inches along the floor from the robot's centre to the middle of a cell. */
    public static double distanceIn(double robotX, double robotY, Alliance alliance, Cell cell) {
        double[] target = cellAimPoint(alliance, cell);
        return Math.hypot(target[0] - robotX, target[1] - robotY);
    }
}
