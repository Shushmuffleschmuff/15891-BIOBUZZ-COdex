package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.HoodController;
import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.utilities.SubsystemManager;

/**
 * Driver/operator TeleOp for the current pollen robot.
 *
 * Gamepad 1: mecanum drive, speed selection, reset Pinpoint/Pedro pose.
 * Gamepad 2: intake, paired shooters, turret jog, hood adjustment, flower plunger.
 */
@TeleOp(name = "BioBuzz TeleOp", group = "Competition")
public class Teleop extends OpMode {
    private static final Pose CORNER_POSE = new Pose(
            Config.RESET_POSE_X, Config.RESET_POSE_Y, Config.RESET_POSE_HEADING);

    private SubsystemManager subsystems;
    private Follower follower;
    private TurretController turret;
    private HoodController hood;

    private double driveSpeed = Config.DRIVE_SPEED_FULL;
    private boolean shooterRunning = false;
    private int intakeState = 0; // -1 reverse, 0 stopped, 1 forward

    @Override
    public void init() {
        subsystems = new SubsystemManager(hardwareMap, telemetry);
        turret = new TurretController(hardwareMap);
        hood = new HoodController(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(CORNER_POSE);
        follower.update();

        // Must come after the follower.update() above: an idle Pedro follower switches the
        // drive motors to BRAKE on its first update, then caches that and leaves them alone.
        subsystems.drive.setZeroPowerBehavior(Config.TELEOP_DRIVE_ZERO_POWER);

        telemetry.addLine("BioBuzz TeleOp initialized");
        telemetry.addData("Turret", !turret.isAvailable() ? "NOT CONFIGURED: " + Config.TURRET
                : (turret.isAngleConfigured() ? "encoder scale ready; manual control "
                + (Config.TURRET_MANUAL_CONTROL_ENABLED ? "enabled" : "disabled")
                : "encoder scale unavailable; turret movement disabled"));
        telemetry.addData("Hood", hood.isAvailable() ? "ready" : "NOT CONFIGURED: check hood_l / hood_r");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Update localization once per loop and reuse the resulting pose.
        follower.update();
        Pose pose = follower.pose();

        // Driver speed selection.
        if (gamepad1.dpadUpWasPressed()) driveSpeed = Config.DRIVE_SPEED_FULL;
        if (gamepad1.dpadDownWasPressed()) driveSpeed = Config.DRIVE_SPEED_SLOW;

        // Reset the Pedro/Pinpoint pose when physically placed at the configured corner.
        if (gamepad1.xWasPressed()) {
            follower.setPose(CORNER_POSE);
            follower.update();
            pose = follower.pose();
        }

        // Robot-centric mecanum drive. The Pinpoint pose is shown below for localization
        // and is available for adding field-centric drive after heading orientation is verified.
        double x = gamepad1.left_stick_x * driveSpeed;
        double y = -gamepad1.left_stick_y * driveSpeed;
        double turn = gamepad1.right_stick_x * driveSpeed;
        subsystems.drive.move(x, y, turn);

        // One intake motor: right trigger feeds in, left trigger reverses.
        int requestedIntakeState = gamepad2.right_trigger > Config.TRIGGER_DEADBAND ? 1
                : (gamepad2.left_trigger > Config.TRIGGER_DEADBAND ? -1 : 0);
        if (requestedIntakeState != intakeState) {
            if (requestedIntakeState > 0) subsystems.intake.intakeRun();
            else if (requestedIntakeState < 0) subsystems.intake.intakeReversed();
            else subsystems.intake.intakeStop();
            intakeState = requestedIntakeState;
        }

        // Both shooter motors run with their own configured RPM target and PIDF.
        boolean shootRequested = gamepad2.right_bumper;
        if (shootRequested != shooterRunning) {
            if (shootRequested) {
                subsystems.shooters.shootBoth(Config.SHOOTER_1_RPM, Config.SHOOTER_2_RPM);
            } else {
                subsystems.shooters.stopBoth();
            }
            shooterRunning = shootRequested;
        }

        // The turret controller uses the 4:1 reduction and a 0..360 degree range.
        // Encoder scaling is configured for the Yellow Jacket 312 RPM motor.
        // Manual jogging remains disabled until direction and mechanical travel are verified.
        turret.update(gamepad2.right_stick_x);

        // hood_l and hood_r move together; the opposed mounting is mirrored in HoodController.
        if (gamepad2.dpadUpWasPressed()) hood.adjust(Config.HOOD_ADJUST_STEP);
        if (gamepad2.dpadDownWasPressed()) hood.adjust(-Config.HOOD_ADJUST_STEP);

        if (gamepad2.aWasPressed()) subsystems.flowerPlunger.toggle();

        telemetry.addData("Drive speed", "%.0f%%", driveSpeed * 100.0);
        telemetry.addData("Pedro X", "%.2f in", pose.x());
        telemetry.addData("Pedro Y", "%.2f in", pose.y());
        telemetry.addData("Pedro heading", "%.1f deg", Math.toDegrees(pose.heading()));
        telemetry.addData("Shooter 1 RPM", "%.0f / %.0f", subsystems.shooters.getShooter1RPM(), Config.SHOOTER_1_RPM);
        telemetry.addData("Shooter 2 RPM", "%.0f / %.0f", subsystems.shooters.getShooter2RPM(), Config.SHOOTER_2_RPM);
        if (turret.isAngleConfigured()) {
            telemetry.addData("Turret angle", "%.1f / %.1f deg",
                    turret.getCurrentPositionDegrees(), turret.getTargetDegrees());
        } else if (turret.isAvailable()) {
            telemetry.addData("Turret angle", "encoder scale unavailable");
        } else {
            telemetry.addData("Turret angle", "motor not configured");
        }
        telemetry.addData("Turret manual", Config.TURRET_MANUAL_CONTROL_ENABLED && turret.isAngleConfigured()
                ? "enabled" : "disabled pending mechanical verification");
        telemetry.addData("Hood", hood.isAvailable() ? String.format("%.2f", hood.getPosition()) : "not configured");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (subsystems != null) {
            subsystems.drive.stop();
            subsystems.intake.intakeStop();
            intakeState = 0;
            subsystems.shooters.stopBoth();
            shooterRunning = false;
        }
        if (turret != null) turret.stop();
    }
}
