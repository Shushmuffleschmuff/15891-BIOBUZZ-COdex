package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

/** Finds hardware without crashing when it is not in the configuration. */
public final class Hardware {
    private Hardware() { }

    /** Looks one name up. Returns null if it is not there. */
    interface Lookup<T> {
        T get(String name);
    }

    /** The first of these names that exists, or null. */
    public static <T> T find(final HardwareMap map, final Class<T> type, String... names) {
        return firstFound(new Lookup<T>() {
            @Override public T get(String name) { return map.tryGet(type, name); }
        }, names);
    }

    static <T> T firstFound(Lookup<T> lookup, String... names) {
        for (String name : names) {
            T device = lookup.get(name);
            if (device != null) return device;
        }
        return null;
    }
}
