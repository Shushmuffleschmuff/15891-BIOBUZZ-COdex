package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Config;

/** Two-servo flower bar. Starts up. */
public class FlowerBar {
    private final LiveServo left;
    private final LiveServo right;
    private boolean down;

    public FlowerBar(HardwareMap map) {
        this(Hardware.find(map, Servo.class, Config.Names.FLOWER_LEFT),
                Hardware.find(map, Servo.class, Config.Names.FLOWER_RIGHT));
    }

    FlowerBar(Servo leftServo, Servo rightServo) {
        // One servo alone would twist the bar, so both are needed.
        boolean both = leftServo != null && rightServo != null;
        left = both ? new LiveServo(leftServo) : null;
        right = both ? new LiveServo(rightServo) : null;
        up();
    }

    public void up() { move(false); }
    public void down() { move(true); }
    public void toggle() { move(!down); }
    public boolean isDown() { return down; }
    public boolean isAvailable() { return left != null; }

    /** Applies position changes made in Panels. */
    public void update() { move(down); }

    private void move(boolean nextDown) {
        if (!isAvailable()) return;
        down = nextDown;
        left.set(down ? Config.Servos.FLOWER_LEFT_DOWN : Config.Servos.FLOWER_LEFT_UP);
        right.set(down ? Config.Servos.FLOWER_RIGHT_DOWN : Config.Servos.FLOWER_RIGHT_UP);
    }
}
