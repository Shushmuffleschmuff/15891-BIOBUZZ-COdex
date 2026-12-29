package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.subsystems.Hardware;
import org.firstinspires.ftc.teamcode.tuning.FlywheelTuner.Motor;
import org.firstinspires.ftc.teamcode.tuning.MotorCommand.Gains;
import org.firstinspires.ftc.teamcode.utilities.PanelsGraphs;

import java.util.List;

/**
 * Finds the flywheel PIDF and bang-bang settings by itself, with the lower motor only. Robot on blocks, NO POLLEN, charged battery.
 * PLAY starts it, B aborts, STOP always cuts the power. It takes 1 to 5 minutes.
 * When it passes, TeleOp uses the new values until the robot restarts. To keep them, copy the lines
 * on the Driver Station into Config.Flywheel. FlywheelTuner decides what to do; this class only
 * reads the sensors, runs the motor and shows the screen.
 */
@TeleOp(name = "Flywheel Auto Tune", group = "Tuning")
public class FlywheelAutoTune extends LinearOpMode {
    private static final double SCREEN_EVERY_S = 0.1;

    private DcMotorEx lower;
    private DcMotorEx upper;
    private FlywheelTuner tuner;
    private boolean saved = false;
    private double volts = Double.NaN;

    // What the motor was last told, so nothing is sent twice.
    private MotorCommand sent = MotorCommand.OFF;

    @Override
    public void runOpMode() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        lower = findMotor(Config.Names.LOWER_SHOOTER_DIRECTION,
                Config.Names.LOWER_SHOOTER, Config.Names.OLD_LOWER_SHOOTER);
        upper = findMotor(Config.Names.UPPER_SHOOTER_DIRECTION,
                Config.Names.UPPER_SHOOTER, Config.Names.OLD_UPPER_SHOOTER);
        showStartScreen();
        waitForStart();

        tuner = new FlywheelTuner(
                lower == null ? Double.NaN : Config.Flywheel.LOWER_RPM,
                Double.NaN, // the upper motor has no encoder, so it cannot be tuned
                Config.Flywheel.TICKS_PER_REV, Config.Flywheel.READY_WITHIN_RPM,
                Config.Flywheel.FULL_POWER_BELOW_RPM, Config.Flywheel.FULL_POWER_ENDS_RPM);
        double nextScreenS = 0;
        try {
            while (opModeIsActive()) {
                for (LynxModule hub : hubs) hub.clearBulkCache(); // one fresh read per loop
                double now = getRuntime();
                boolean screenDue = now >= nextScreenS;
                if (screenDue) volts = readBattery();
                // Start+B pairs a gamepad, so it must not count as B.
                if ((gamepad1.b && !gamepad1.start) || (gamepad2.b && !gamepad2.start)) tuner.abort();
                tune(now);
                if (screenDue) {
                    nextScreenS = now + SCREEN_EVERY_S;
                    showProgress();
                }
                if (tuner.state().isOver()) sleep(20); // only the screen is left to do
            }
        } finally {
            coast(lower);
            coast(upper);
        }
    }

    /** One step: read the motor being tuned, ask the tuner, do what it says. */
    private void tune(double now) {
        DcMotorEx motor = tuner.motor() == Motor.LOWER ? lower : upper;
        double ticks = 0;
        double hubRpm = 0;
        if (motor != null && !tuner.state().isOver()) {
            ticks = motor.getCurrentPosition();
            hubRpm = motor.getVelocity() * 60.0 / Config.Flywheel.TICKS_PER_REV;
        }
        MotorCommand command = tuner.update(now, ticks, hubRpm, volts);
        if (motor != null) send(motor, command);
        if (tuner.state() == FlywheelTuner.State.DONE && !saved) save();
    }

    private void send(DcMotorEx motor, MotorCommand command) {
        if (command == sent) return;
        sent = command;
        switch (command.kind) {
            case POWER:
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setPower(command.power);
                break;
            case HOLD_SPEED:
                holdSpeed(motor, command);
                break;
            default:
                coast(motor);
        }
    }

    private void holdSpeed(DcMotorEx motor, MotorCommand command) {
        Gains g = command.gains;
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(g.p, g.i, g.d, g.f));
        double ticksPerS = command.rpm * Config.Flywheel.TICKS_PER_REV / 60.0;
        // Changing mode re-sends the last power as a speed. If that were 0 the hub would brake the
        // wheel for a moment, so set the matching power first.
        double sdkMax = motor.getMotorType().getAchieveableMaxTicksPerSecond();
        if (sdkMax > 0) motor.setPower(Math.min(1.0, ticksPerS / sdkMax));
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(ticksPerS);
    }

    /** Zero power in RUN_USING_ENCODER brakes, so leave that mode first. */
    private static void coast(DcMotorEx motor) {
        if (motor == null) return;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
    }

    private DcMotorEx findMotor(DcMotorSimple.Direction direction, String... names) {
        DcMotorEx motor = Hardware.find(hardwareMap, DcMotorEx.class, names);
        if (motor == null) return null;
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        coast(motor);
        return motor;
    }

    /** The lowest reading of all the hubs, or NaN if there is none. */
    private double readBattery() {
        double lowest = Double.NaN;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0 && !(v >= lowest)) lowest = v;
        }
        return lowest;
    }

    /** Only called when every motor passed. Panels and TeleOp use these until a restart. */
    private void save() {
        saved = true;
        Gains low = tuner.result(Motor.LOWER);
        if (low != null) {
            Config.Flywheel.LOWER_P = low.p;
            Config.Flywheel.LOWER_I = low.i;
            Config.Flywheel.LOWER_D = low.d;
            Config.Flywheel.LOWER_F = low.f;
        }
        Gains up = tuner.result(Motor.UPPER);
        if (up != null) {
            Config.Flywheel.UPPER_P = up.p;
            Config.Flywheel.UPPER_I = up.i;
            Config.Flywheel.UPPER_D = up.d;
            Config.Flywheel.UPPER_F = up.f;
        }
        Config.Flywheel.FULL_POWER_BELOW_RPM = tuner.fullPowerBelowRpm();
        Config.Flywheel.FULL_POWER_ENDS_RPM = tuner.fullPowerEndsRpm();
        RobotLog.ii("FlywheelAutoTune", "Paste into Config.Flywheel:\n" + tuner.pasteBlock());
    }

    private void showStartScreen() {
        telemetry.addLine("FLYWHEEL AUTO TUNE");
        telemetry.addLine("Robot on blocks. NO POLLEN. Hands clear. Charged battery.");
        telemetry.addLine("PLAY starts it by itself (1 to 5 minutes). B aborts.");
        telemetry.addData("Lower motor", lower == null ? "NOT FOUND" : "found");
        telemetry.addLine("Upper motor: not tuned, it has no encoder. It uses the lower motor's numbers.");
        telemetry.update();
    }

    private void showProgress() {
        boolean isLower = tuner.motor() == Motor.LOWER;
        double rpm = tuner.measuredRpm();
        double target = tuner.commandedRpm();
        telemetry.addData("State", tuner.state());
        if (!tuner.state().isOver()) {
            telemetry.addData("Motor", "%s, %.0f s of 300, B aborts", tuner.motor(), tuner.elapsedS());
            telemetry.addData("Speed", "%.0f RPM (asked for %.0f)", rpm, target);
            telemetry.addLine(tuner.detail());
        } else {
            telemetry.addLine(tuner.message());
        }
        if (saved) {
            telemetry.addLine("In use until the robot restarts. To keep, paste into Config.Flywheel:");
            telemetry.addLine(tuner.pasteBlock());
        }
        telemetry.update();
        PanelsGraphs.send(isLower ? rpm : Double.NaN, isLower ? target : Double.NaN,
                isLower ? Double.NaN : rpm, isLower ? Double.NaN : target, Double.NaN, Double.NaN);
    }
}
