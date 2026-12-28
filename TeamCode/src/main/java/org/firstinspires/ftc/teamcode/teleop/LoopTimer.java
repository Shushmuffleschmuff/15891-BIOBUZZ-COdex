package org.firstinspires.ftc.teamcode.teleop;

/** Measures how long loops take. The numbers cover the last full second. */
public final class LoopTimer {
    private static final double WINDOW_S = 1.0;

    private boolean started;
    private double lastS;
    private double totalS;
    private double longestS;
    private int loops;
    private double averageMs;
    private double worstMs;

    /** Call once at the top of every loop. */
    public void update(double nowS) {
        if (!started) {
            started = true;
            lastS = nowS;
            return;
        }
        double loopS = nowS - lastS;
        lastS = nowS;
        totalS += loopS;
        longestS = Math.max(longestS, loopS);
        loops++;
        if (totalS >= WINDOW_S) finishWindow();
    }

    private void finishWindow() {
        averageMs = totalS / loops * 1000.0;
        worstMs = longestS * 1000.0;
        totalS = 0.0;
        longestS = 0.0;
        loops = 0;
    }

    public double averageMs() { return averageMs; }

    public double worstMs() { return worstMs; }
}
