package org.firstinspires.ftc.teamcode.utilities;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

/** Sends the six numbers worth graphing while tuning. The Panels Graph widget draws each one. */
public final class PanelsGraphs {
    private PanelsGraphs() { }

    /** Call once per loop. A Panels problem must never stop the robot, so errors are ignored. */
    public static void send(double lowerRpm, double lowerTarget, double upperRpm, double upperTarget,
                            double turretDeg, double turretTargetDeg) {
        try {
            TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
            add(panels, "Lower RPM", lowerRpm);
            add(panels, "Lower target", lowerTarget);
            add(panels, "Upper RPM", upperRpm);
            add(panels, "Upper target", upperTarget);
            add(panels, "Turret deg", turretDeg);
            add(panels, "Turret target", turretTargetDeg);
            panels.update();
        } catch (Exception | LinkageError ignored) {
            // No dashboard this loop. The robot keeps driving.
        }
    }

    private static void add(TelemetryManager panels, String name, double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) return;
        panels.addData(name, String.valueOf(Math.round(value * 10.0) / 10.0));
    }
}
