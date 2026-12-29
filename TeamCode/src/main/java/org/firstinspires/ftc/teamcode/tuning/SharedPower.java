package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelPidf;

/**
 * Turns the tuner's command into one power for both shooter motors. They turn the same flywheel, so
 * they must always get the same power. Holding a speed uses the same FlywheelPidf as TeleOp, so the
 * numbers found here work there.
 */
final class SharedPower {
    private final FlywheelPidf pidf = new FlywheelPidf();
    private MotorCommand holding;

    /** Call once per loop. rpm is the speed from the lower motor's encoder. */
    double powerFor(MotorCommand command, double rpm, double nowS) {
        if (command.kind != MotorCommand.Kind.HOLD_SPEED) {
            pidf.pause();
            return command.power; // 0 for OFF
        }
        if (command != holding) {
            holding = command; // new numbers to test, so start clean
            pidf.reset();
        }
        MotorCommand.Gains g = command.gains;
        return pidf.update(command.rpm, rpm, nowS, g.p, g.i, g.d, g.f);
    }
}
