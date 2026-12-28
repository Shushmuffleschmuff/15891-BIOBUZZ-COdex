package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * A motor that is only written to when its power really changes, to keep the loop fast. A stop is
 * sent once more a little later, so one lost message cannot leave the motor running.
 * Call setPower() every loop.
 */
final class LiveMotor {
    /** Smaller power changes than this are not worth a write. */
    static final double SMALLEST_CHANGE = 0.005;

    private final DcMotor motor;
    private double sent = Double.NaN; // unknown, so the first write is always sent
    private double stopAgainAtS = Double.NaN; // NaN = nothing to repeat
    private int reconnects = HubReconnect.count();

    LiveMotor(DcMotor motor) { this.motor = motor; }

    void setPower(double power) { setPower(power, System.nanoTime() / 1e9); }

    void setPower(double power, double nowS) {
        if (reconnects != HubReconnect.count()) {
            reconnects = HubReconnect.count();
            sent = Double.NaN;
        }
        if (power == sent) {
            if (power == 0.0 && nowS >= stopAgainAtS) {
                motor.setPower(0.0);
                stopAgainAtS = Double.NaN;
            }
            return;
        }
        boolean startOrStop = power == 0.0 || sent == 0.0;
        if (!startOrStop && Math.abs(power - sent) < SMALLEST_CHANGE) return;
        write(power, nowS);
    }

    /** Always sent, even if the motor should already be stopped. */
    void stop() { write(0.0, System.nanoTime() / 1e9); }

    private void write(double power, double nowS) {
        motor.setPower(power);
        sent = power;
        stopAgainAtS = power == 0.0 ? nowS + HubReconnect.SDK_IGNORES_REPEATS_S : Double.NaN;
    }
}
