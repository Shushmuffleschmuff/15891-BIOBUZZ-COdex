package org.firstinspires.ftc.teamcode.auton.Pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerBar;
import org.firstinspires.ftc.teamcode.subsystems.Flywheels;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.HubReconnect;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.ShootSequence;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.teleop.AutoShot;

import java.util.List;

/** Shared lifecycle, mechanisms, and Ivy commands for Pedro autonomous OpModes. */
public abstract class PedroAuton extends LinearOpMode {
    protected Follower follower;

    private List<LynxModule> hubs;
    private Intake intake;
    private Gate gate;
    private Hood hood;
    private FlowerBar flowerBar;
    private Flywheels flywheels;
    private Turret turret;

    protected abstract Pose startPose();

    protected abstract Command autoRoutine();

    @Override
    public final void runOpMode() throws InterruptedException {
        Scheduler.reset();
        try {
            initializeRobot();
            waitForStart();
            if (!opModeIsActive()) return;

            Scheduler.schedule(autoRoutine());
            while (opModeIsActive()) {
                beginLoop();
                follower.update();
                updateMechanisms();
                Scheduler.execute();
                showTelemetry();
            }
        } finally {
            Scheduler.reset();
            stopMechanisms();
        }
    }

    private void initializeRobot() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        HubReconnect.check(hubs);

        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        hood = new Hood(hardwareMap);
        flowerBar = new FlowerBar(hardwareMap);
        flywheels = new Flywheels(hardwareMap);
        turret = new Turret(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose());
        follower.update();
    }

    private void beginLoop() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        HubReconnect.check(hubs);
    }

    private void updateMechanisms() {
        flywheels.update();
        gate.update();
        hood.update();
        flowerBar.update();
        turret.update();
    }

    private void showTelemetry() {
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }

        telemetry.update();
    }

    private void stopMechanisms() {
        if (gate != null) gate.close();
        if (flowerBar != null) flowerBar.up();
        if (intake != null) intake.stop();
        if (flywheels != null) flywheels.stop();
        if (turret != null) turret.stop();
    }

    protected final Command intakeIn() {
        return instant(intake, intake::in);
    }

    protected final Command intakeOut() {
        return instant(intake, intake::out);
    }

    protected final Command intakeStop() {
        return instant(intake, intake::stop);
    }

    protected final Command flowerBarDown() {
        return instant(flowerBar, flowerBar::down);
    }

    protected final Command flowerBarUp() {
        return instant(flowerBar, flowerBar::up);
    }

    protected final Command gateOpen() {
        return instant(gate, gate::open);
    }

    protected final Command gateClose() {
        return instant(gate, gate::close);
    }

    protected final Command hoodTo(double position) {
        return instant(hood, () -> hood.setPosition(position));
    }

    protected final Command flywheelsOn() {
        return instant(flywheels, () -> {
            if (!flywheels.isOn()) flywheels.start();
        });
    }

    protected final Command flywheelsOff() {
        return instant(flywheels, () -> {
            if (flywheels.isOn()) flywheels.stop();
        });
    }

    /** Holds the turret at its current angle; turret.update() keeps the controller running. */
    protected final Command turretHold() {
        return instant(turret, turret::hold);
    }

    protected final Command turretAimAtAngle(double angleDeg, double rateDegPerS) {
        return instant(turret, () -> turret.aimAtAngle(angleDeg, rateDegPerS));
    }

    /**
     * Keeps aiming at a point in the same field coordinate frame as follower.pose().
     * Schedule independently, or pair with path following in a deadline group.
     */
    protected final Command turretAimAtPoint(double targetX, double targetY) {
        return new CommandBuilder()
                .setExecute(() -> {
                    Pose pose = follower.pose();
                    turret.aimAt(
                            pose.x(), pose.y(), pose.heading(),
                            0.0, 0.0, 0.0,
                            targetX, targetY
                    );
                })
                .setDone(() -> false)
                .setEnd(condition -> turret.hold())
                .requiring(turret);
    }

    /** Runs the TeleOp spin-up, gate delay, and timed feed sequence once. Flywheels stay on. */
    protected final Command shoot() {
        AutoShot autoShot = new AutoShot();
        ShootSequence shootSequence = new ShootSequence();
        boolean[] pressPending = {true};
        boolean[] feeding = {false};
        boolean[] finished = {false};

        return new CommandBuilder()
                .setStart(() -> {
                    if (!flywheels.isOn()) flywheels.start();
                })
                .setExecute(() -> {
                    double nowS = System.nanoTime() / 1e9;
                    boolean shooting = autoShot.update(pressPending[0], false, feeding[0], nowS);
                    pressPending[0] = false;
                    ShootSequence.Output output = shootSequence.update(
                            shooting,
                            flywheels.atSpeed(),
                            nowS
                    );

                    if (output.flywheel && !flywheels.isOn()) flywheels.start();
                    if (output.gateOpen) gate.open();
                    else gate.close();
                    if (output.feed) intake.in();
                    else intake.idle();

                    feeding[0] = output.feed;
                    finished[0] = !shooting;
                })
                .setDone(() -> finished[0])
                .setEnd(condition -> {
                    gate.close();
                    intake.idle();
                })
                .requiring(flywheels, gate, intake);
    }

    private Command instant(Object requirement, Runnable action) {
        return Commands.instant(action).requiring(requirement);
    }
}
