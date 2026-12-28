package org.firstinspires.ftc.teamcode.teleop;

/** A button that must be held for a while. Fires once, then waits for a release. */
public final class HoldButton {
    private final double holdS;
    private boolean wasPressed;
    private boolean fired;
    private double pressedAtS;

    public HoldButton(double holdS) {
        this.holdS = holdS;
    }

    /** True once per hold, on the loop where the button has been down long enough. */
    public boolean update(boolean pressed, double nowS) {
        if (!pressed) {
            wasPressed = false;
            fired = false;
            return false;
        }
        if (!wasPressed) {
            wasPressed = true;
            pressedAtS = nowS;
        }
        if (fired || nowS - pressedAtS < holdS) return false;
        fired = true;
        return true;
    }
}
