package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Config;

/** Two hood servos moving together with incremental position control. */
public class Hood {

    private static final double HOOD_INCREMENT = 0.005;

    private final LiveServo left;
    private final LiveServo right;

    private double commandedPosition = Config.Servos.HOOD;

    public Hood(HardwareMap map) {
        this(
                Hardware.find(map, Servo.class, Config.Names.HOOD_LEFT),
                Hardware.find(map, Servo.class, Config.Names.HOOD_RIGHT)
        );
    }

    Hood(Servo leftServo, Servo rightServo) {
        if (leftServo == null || rightServo == null) {
            left = null;
            right = null;
            return;
        }

        leftServo.setDirection(Servo.Direction.FORWARD);
        rightServo.setDirection(
                Config.Names.HOOD_RIGHT_REVERSED
                        ? Servo.Direction.REVERSE
                        : Servo.Direction.FORWARD
        );

        left = new LiveServo(leftServo);
        right = new LiveServo(rightServo);

        update();
    }

    /** Increase hood position by one step. */
    public void increase() {
        setPosition(commandedPosition + HOOD_INCREMENT);
    }

    /** Decrease hood position by one step. */
    public void decrease() {
        setPosition(commandedPosition - HOOD_INCREMENT);
    }

    /** Set hood position, clamped to configured limits. */
    public void setPosition(double position) {
        commandedPosition = Math.max(
                Config.Servos.HOOD_MIN,
                Math.min(Config.Servos.HOOD_MAX, position)
        );
        update();
    }

    /** Apply the commanded position to both servos. */
    public void update() {
        if (!isAvailable()) return;

        left.set(position());
        right.set(position());
    }

    public double position() {
        return commandedPosition;
    }

    public boolean isAvailable() {
        return left != null && right != null;
    }
}
