package org.firstinspires.ftc.teamcode.tuning;

/**
 * Works out RPM from encoder position. The hub's own speed reading moves in steps of about 43 RPM on
 * a 28 tick encoder. Fitting a straight line through the last WINDOW_S of positions is much finer.
 */
final class SpeedMeter {
    static final double WINDOW_S = 0.12;
    private static final int SIZE = 128;

    private final double ticksPerRev;
    private final double[] times = new double[SIZE];
    private final double[] ticks = new double[SIZE];
    private int newest = -1;
    private int count = 0;

    SpeedMeter(double ticksPerRev) {
        this.ticksPerRev = ticksPerRev;
    }

    void reset() {
        newest = -1;
        count = 0;
    }

    void add(double nowS, double position) {
        if (count > 0 && nowS <= times[newest]) return;
        newest = (newest + 1) % SIZE;
        times[newest] = nowS;
        ticks[newest] = position;
        count = Math.min(count + 1, SIZE);
    }

    /** Slope of the best-fit line through the recent positions, in RPM. 0 until there are 2. */
    double rpm() {
        if (count < 2) return 0;
        double t0 = times[newest];
        double x0 = ticks[newest];
        double n = 0, sumT = 0, sumX = 0, sumTT = 0, sumTX = 0;
        for (int back = 0; back < count; back++) {
            int k = (newest - back + SIZE) % SIZE;
            double t = times[k] - t0;
            if (t < -WINDOW_S && n >= 2) break;
            double x = ticks[k] - x0;
            n++;
            sumT += t;
            sumX += x;
            sumTT += t * t;
            sumTX += t * x;
        }
        double slope = (n * sumTX - sumT * sumX) / (n * sumTT - sumT * sumT);
        return slope * 60.0 / ticksPerRev;
    }
}
