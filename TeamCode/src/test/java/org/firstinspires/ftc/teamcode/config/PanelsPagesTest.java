package org.firstinspires.ftc.teamcode.config;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.teamcode.utilities.PanelsGraphs;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.Arrays;
import java.util.TreeSet;

/** Keeps the Panels dashboard to four short lists of plain numbers. */
public class PanelsPagesTest {

    @Test
    public void onlyTheFourTuningClassesAreInPanels() {
        TreeSet<String> shown = new TreeSet<>();
        if (Config.class.isAnnotationPresent(Configurable.class)) shown.add("Config");
        for (Class<?> c : Config.class.getDeclaredClasses()) {
            if (c.isAnnotationPresent(Configurable.class)) shown.add(c.getSimpleName());
        }
        assertEquals(new TreeSet<>(Arrays.asList("Feed", "Flywheel", "Servos", "Turret")), shown);
    }

    @Test
    public void everyLiveValueIsADouble() {
        for (Class<?> c : Config.class.getDeclaredClasses()) {
            if (!c.isAnnotationPresent(Configurable.class)) continue;
            int live = 0;
            for (Field f : c.getDeclaredFields()) {
                int m = f.getModifiers();
                if (!Modifier.isPublic(m) || !Modifier.isStatic(m) || Modifier.isFinal(m)) continue;
                assertSame(f + " must be a double", double.class, f.getType());
                live++;
            }
            assertTrue(c.getSimpleName() + " has nothing to tune", live > 0);
        }
    }

    @Test
    public void graphsNeverThrow() {
        PanelsGraphs.send(3500, 3500, 4150, 4150, 10, 12);
        PanelsGraphs.send(Double.NaN, Double.POSITIVE_INFINITY, 0, 0, 0, 0);
    }
}
