package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.Servo;

/** A servo that is only written to when its position changes, to keep the loop fast. */
final class LiveServo {
    private final Servo servo;
    private double sent = Double.NaN; // never equal, so the first set() is always sent

    private int reconnects = HubReconnect.count();

    LiveServo(Servo servo) { this.servo = servo; }

    void set(double position) {
        if (reconnects != HubReconnect.count()) {
            reconnects = HubReconnect.count();
            sent = Double.NaN;
        }
        // The SDK stops the OpMode if it is given NaN, which can be typed into Panels.
        if (position == sent || Double.isNaN(position)) return;
        servo.setPosition(position);
        sent = position;
    }
}
