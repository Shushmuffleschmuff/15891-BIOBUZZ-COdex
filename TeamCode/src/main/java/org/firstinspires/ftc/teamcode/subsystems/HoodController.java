package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Config;

/** Controls hood_l and hood_r together; software reversal mirrors their opposed mounting. */
public class HoodController {
    private final Servo leftServo;
    private final Servo rightServo;
    private final boolean available;
    private double position = Config.HOOD_INITIAL_POSITION;

    public HoodController(HardwareMap hardwareMap) {
        leftServo = hardwareMap.tryGet(Servo.class, Config.HOOD_LEFT);
        rightServo = hardwareMap.tryGet(Servo.class, Config.HOOD_RIGHT);
        available = leftServo != null && rightServo != null;

        if (available) {
            leftServo.setDirection(Servo.Direction.FORWARD);
            rightServo.setDirection(Config.HOOD_RIGHT_REVERSED
                    ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            setPosition(Config.HOOD_INITIAL_POSITION);
        }
    }

    /** Set a normalized hood position (0.0 to 1.0). */
    public void setPosition(double nextPosition) {
        position = clip(nextPosition, Config.HOOD_MIN_POSITION, Config.HOOD_MAX_POSITION);
        if (available) {
            // Both servos receive the same logical position. The right servo's
            // direction reversal mirrors its physical motion.
            leftServo.setPosition(position);
            rightServo.setPosition(position);
        }
    }

    public void adjust(double delta) {
        setPosition(position + delta);
    }

    public double getPosition() { return position; }
    public boolean isAvailable() { return available; }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
