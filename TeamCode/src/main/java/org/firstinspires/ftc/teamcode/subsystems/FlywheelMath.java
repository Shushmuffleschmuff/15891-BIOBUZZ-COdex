package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.Config;

/** Flywheel unit conversions and the "up to speed" check. */
final class FlywheelMath {
    private FlywheelMath() { }

    static double rpmToTicksPerS(double rpm) {
        return rpm * Config.Flywheel.TICKS_PER_REV / 60.0;
    }

    static double ticksPerSToRpm(double ticksPerS) {
        return ticksPerS * 60.0 / Config.Flywheel.TICKS_PER_REV;
    }

    static boolean atSpeed(double rpm, double targetRpm, double withinRpm) {
        return Math.abs(rpm - targetRpm) <= withinRpm;
    }
}
