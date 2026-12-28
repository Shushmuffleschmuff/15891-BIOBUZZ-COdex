package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Config;

/** Flower bar, moved by one servo. Starts up. */
public class FlowerBar {
    private final LiveServo servo;
    private boolean down;

    public FlowerBar(HardwareMap map) {
        this(Hardware.find(map, Servo.class, Config.Names.FLOWER_BAR));
    }

    FlowerBar(Servo flowerServo) {
        servo = flowerServo == null ? null : new LiveServo(flowerServo);
        up();
    }

    public void up() { move(false); }
    public void down() { move(true); }
    public void toggle() { move(!down); }
    public boolean isDown() { return down; }
    public boolean isAvailable() { return servo != null; }

    /** Applies position changes made in Panels. */
    public void update() { move(down); }

    private void move(boolean nextDown) {
        if (!isAvailable()) return;
        down = nextDown;
        servo.set(down ? Config.Servos.FLOWER_DOWN : Config.Servos.FLOWER_UP);
    }
}
