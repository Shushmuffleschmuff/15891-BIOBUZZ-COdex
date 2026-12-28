package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.config.Config;

/** Existing two-servo flower plunger mechanism. */
public class FlowerPlunger {
    private boolean down;
    private final Servo servoLeft;
    private final Servo servoRight;

    public FlowerPlunger(HardwareMap hmap) {
        servoLeft = hmap.get(Servo.class, Config.FLOWER_PLUNGER_LEFT);
        servoRight = hmap.get(Servo.class, Config.FLOWER_PLUNGER_RIGHT);
        raise();
    }

    public void toggle() {
        if (down) raise(); else lower();
    }

    public void raise() {
        servoLeft.setPosition(Config.FLOWER_LEFT_UP);
        servoRight.setPosition(Config.FLOWER_RIGHT_UP);
        down = false;
    }

    public void lower() {
        servoLeft.setPosition(Config.FLOWER_LEFT_DOWN);
        servoRight.setPosition(Config.FLOWER_RIGHT_DOWN);
        down = true;
    }

    public boolean isDown() { return down; }
}
