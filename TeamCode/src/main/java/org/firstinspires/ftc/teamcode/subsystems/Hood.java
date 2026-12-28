package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Config;

/** Two hood servos moving together. Change the angle with Config.Servos.HOOD. */
public class Hood {
    private final LiveServo left;
    private final LiveServo right;

    public Hood(HardwareMap map) {
        this(Hardware.find(map, Servo.class, Config.Names.HOOD_LEFT),
                Hardware.find(map, Servo.class, Config.Names.HOOD_RIGHT));
    }

    Hood(Servo leftServo, Servo rightServo) {
        // One servo alone would fight the linkage, so both are needed.
        if (leftServo == null || rightServo == null) {
            left = null;
            right = null;
            return;
        }
        leftServo.setDirection(Servo.Direction.FORWARD);
        rightServo.setDirection(Config.Names.HOOD_RIGHT_REVERSED
                ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        left = new LiveServo(leftServo);
        right = new LiveServo(rightServo);
        update();
    }

    /** Applies the live hood position. */
    public void update() {
        if (!isAvailable()) return;
        double position = position();
        left.set(position);
        right.set(position);
    }

    /** The commanded position, kept inside the hood limits. */
    public double position() {
        return Math.max(Config.Servos.HOOD_MIN,
                Math.min(Config.Servos.HOOD_MAX, Config.Servos.HOOD));
    }

    public boolean isAvailable() { return left != null; }
}
