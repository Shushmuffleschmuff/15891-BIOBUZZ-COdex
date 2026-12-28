package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.lynx.LynxModule;

import java.util.Collections;
import java.util.List;

/**
 * Motors and servos are only written to when their value changes. If a hub drops out for a moment
 * (loose cable, static, low battery), a write can be lost without an error. So when a hub comes
 * back, count goes up, and everything that remembers what it sent sends it again.
 */
public final class HubReconnect {
    /** The SDK ignores a repeated value for half a second, so waiting longer makes it really go out. */
    static final double SDK_IGNORES_REPEATS_S = 0.6;

    private static List<LynxModule> hubs = Collections.emptyList();
    private static int count;
    private static boolean wasLost;
    private static double secondTimeS = Double.NaN;

    private HubReconnect() {}

    static int count() { return count; }

    static void sendEverythingAgain() { count++; }

    /** True while a hub is not answering. Its motors then read 0, so do not believe them. */
    static boolean isLost() {
        for (LynxModule hub : hubs) if (hub.isNotResponding()) return true;
        return false;
    }

    /** Call once per loop. True on the loops where everything has to be sent again. */
    public static boolean check(List<LynxModule> allHubs) {
        hubs = allHubs;
        double nowS = System.nanoTime() / 1e9;
        boolean lost = isLost();
        boolean cameBack = wasLost && !lost;
        wasLost = lost;
        if (cameBack) secondTimeS = nowS + SDK_IGNORES_REPEATS_S;
        boolean secondTime = nowS >= secondTimeS;
        if (secondTime) secondTimeS = Double.NaN;
        if (cameBack || secondTime) sendEverythingAgain();
        return cameBack || secondTime;
    }
}
