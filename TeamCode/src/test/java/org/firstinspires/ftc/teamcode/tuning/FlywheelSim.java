package org.firstinspires.ftc.teamcode.tuning;

/**
 * A simulated shooter motor and REV hub. The hub sees speed as ticks counted in the last 50 ms,
 * which is where the 43 RPM steps come from. How often it renews that is not published, so tests use
 * both 50 ms and 10 ms. The power comes from the real SharedPower, once per robot loop.
 */
final class FlywheelSim {
    static final double DT = 0.001;
    static final double TICKS_PER_REV = 28;

    double freeRpm;
    double spinUpTau;
    double friction;
    double restingVolts = 12.8;
    /** 1 normal, 0 dead, -1 reversed. */
    double encoderSign = 1;
    int hubPeriodMs = 50;
    int robotLoopMs = 8;

    double time = 0;
    double rpm = 0;
    double exactTicks = 0;
    double output = 0;
    double lowestOutput = 0;
    private int steps = 0;
    private final double[] lastTicks = new double[50];
    private double hubTicksPerS = 0;
    private final SharedPower sharedPower = new SharedPower();

    FlywheelSim(double freeRpm, double spinUpTau, double friction) {
        this.freeRpm = freeRpm;
        this.spinUpTau = spinUpTau;
        this.friction = friction;
    }

    double ticks() { return Math.floor(exactTicks) * encoderSign; }
    double hubRpm() { return hubTicksPerS * 60 / TICKS_PER_REV; }
    double volts() { return restingVolts - 1.5 * Math.max(0, output - rpm / freeRpm); }

    void step(MotorCommand c) {
        // The speed counted over the last 50 ms: this slot is 50 ms old.
        if (steps % hubPeriodMs == 0) hubTicksPerS = (ticks() - lastTicks[steps % 50]) / 0.05;
        if (steps % robotLoopMs == 0) output = sharedPower.powerFor(c, hubRpm(), time);
        lastTicks[steps++ % 50] = ticks();
        lowestOutput = Math.min(lowestOutput, output);

        // Coasting: only friction slows the wheel.
        double drive = c.powered() ? output * volts() / 12.8 - rpm / freeRpm : 0;
        double push = drive - (rpm > 0 ? friction : 0);
        if (rpm <= 0 && drive < friction) push = 0;
        rpm = Math.max(0, rpm + push * freeRpm / spinUpTau * DT);
        exactTicks += rpm / 60 * TICKS_PER_REV * DT;
        time += DT;
    }
}
