package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.Config;

/** Gate that lets pollen into the flywheels. Starts closed. */
public class Gate {
    private final LiveServo servo;
    private boolean open;

    public Gate(HardwareMap map) {
        this(Hardware.find(map, Servo.class, Config.Names.GATE),
                Hardware.find(map, Servo.class, Config.Names.SORTER));
    }

    Gate(Servo gate, Servo sorter) {
        servo = gate == null ? null : new LiveServo(gate);
        // The old sorter sits in the pollen's path unless it is parked.
        if (sorter != null) sorter.setPosition(Config.Servos.SORTER_PARKED);
        close();
    }

    public void open() { move(true); }
    public void close() { move(false); }
    public void toggle() { move(!open); }
    public boolean isOpen() { return open; }
    public boolean isAvailable() { return servo != null; }

    /** Applies position changes made in Panels. */
    public void update() { move(open); }

    private void move(boolean nextOpen) {
        if (servo == null) return;
        open = nextOpen;
        servo.set(open ? Config.Servos.GATE_OPEN : Config.Servos.GATE_CLOSED);
    }
}
