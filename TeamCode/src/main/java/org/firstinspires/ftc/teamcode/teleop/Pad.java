package org.firstinspires.ftc.teamcode.teleop;

/** The gamepad buttons TeleOp uses, as plain data so the controls can be unit tested. */
public final class Pad {
    public double leftStickX, leftStickY, rightStickX;
    public double leftTrigger, rightTrigger;
    public boolean a, b, x, y, start, leftBumper, rightBumper;
    public boolean dpadUp, dpadDown, dpadLeft, dpadRight;

    /** Buttons that are down now but were up in the last loop. */
    Pad newPresses(Pad before) {
        Pad fresh = new Pad();
        // Start+A and Start+B pair a gamepad with the Driver Station, so they are not ours.
        fresh.a = a && !before.a && !start;
        fresh.b = b && !before.b && !start;
        fresh.y = y && !before.y;
        fresh.leftBumper = leftBumper && !before.leftBumper;
        fresh.rightBumper = rightBumper && !before.rightBumper;
        fresh.dpadUp = dpadUp && !before.dpadUp;
        fresh.dpadDown = dpadDown && !before.dpadDown;
        fresh.dpadLeft = dpadLeft && !before.dpadLeft;
        fresh.dpadRight = dpadRight && !before.dpadRight;
        return fresh;
    }

    /** Mechanism buttons from two gamepads joined together. Sticks are left out on purpose. */
    static Pad either(Pad one, Pad two) {
        Pad both = new Pad();
        both.leftTrigger = Math.max(one.leftTrigger, two.leftTrigger);
        both.rightTrigger = Math.max(one.rightTrigger, two.rightTrigger);
        both.a = one.a || two.a;
        both.b = one.b || two.b;
        both.x = one.x || two.x;
        both.y = one.y || two.y;
        both.leftBumper = one.leftBumper || two.leftBumper;
        both.rightBumper = one.rightBumper || two.rightBumper;
        both.dpadUp = one.dpadUp || two.dpadUp;
        both.dpadDown = one.dpadDown || two.dpadDown;
        both.dpadLeft = one.dpadLeft || two.dpadLeft;
        both.dpadRight = one.dpadRight || two.dpadRight;
        return both;
    }
}
