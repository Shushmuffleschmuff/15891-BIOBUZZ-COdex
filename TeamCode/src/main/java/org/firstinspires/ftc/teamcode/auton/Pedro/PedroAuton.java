package org.firstinspires.ftc.teamcode.auton.Pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.config.Config;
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

public abstract class PedroAuton extends LinearOpMode {

    protected Follower follower;

    protected final Alliance alliance = Alliance.RED;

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

            // Fixed-angle turret control is used by TipsX2.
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

    // ---------------------------------------------------------
    // INITIALIZATION
    // ---------------------------------------------------------

    private void initializeRobot() {

        hubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(
                    LynxModule.BulkCachingMode.MANUAL
            );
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

    // ---------------------------------------------------------
    // MECHANISM UPDATES
    // ---------------------------------------------------------

    private void updateMechanisms() {

        flywheels.update();
        gate.update();
        hood.update();
        flowerBar.update();
        turret.update();
    }

    private void showTelemetry() {

        Pose pose = follower.pose();

        telemetry.addData("X", pose.x());
        telemetry.addData("Y", pose.y());
        telemetry.addData("Heading", pose.heading());

        telemetry.addData("Alliance", alliance);

        telemetry.addData("Turret Angle", turret.angleDeg());
        telemetry.addData("Turret Target", turret.targetDeg());
        telemetry.addData("Turret Mode", turret.mode());
        telemetry.addData("Turret On Target", turret.onTarget());

        telemetry.addData(
                "Flywheel RPM Target",
                Config.Flywheel.LOWER_RPM
        );

        if (follower.currentPath() != null) {

            telemetry.addData(
                    "Path Distance Remaining",
                    follower.distanceToEndpoint()
            );

            telemetry.addData(
                    "Path Number",
                    follower.pathIndex()
            );
        }

        telemetry.update();
    }

    // ---------------------------------------------------------
    // STOP MECHANISMS
    // ---------------------------------------------------------

    private void stopMechanisms() {

        if (gate != null) gate.close();
        if (flowerBar != null) flowerBar.up();
        if (intake != null) intake.stop();
        if (flywheels != null) flywheels.stop();
        if (turret != null) turret.stop();
    }

    // ---------------------------------------------------------
    // INTAKE
    // ---------------------------------------------------------

    protected final Command intakeIn() {
        return instant(intake, intake::in);
    }

    protected final Command intakeOut() {
        return instant(intake, intake::out);
    }

    protected final Command intakeStop() {
        return instant(intake, intake::stop);
    }

    // ---------------------------------------------------------
    // FLOWER BAR
    // ---------------------------------------------------------

    protected final Command flowerBarDown() {
        return instant(flowerBar, flowerBar::down);
    }

    protected final Command flowerBarUp() {
        return instant(flowerBar, flowerBar::up);
    }

    // ---------------------------------------------------------
    // GATE
    // ---------------------------------------------------------

    protected final Command gateOpen() {
        return instant(gate, gate::open);
    }

    protected final Command gateClose() {
        return instant(gate, gate::close);
    }

    // ---------------------------------------------------------
    // HOOD
    // ---------------------------------------------------------

    protected final Command hoodTo(double position) {

        return instant(
                hood,
                () -> hood.setPosition(position)
        );
    }

    // ---------------------------------------------------------
    // FLYWHEELS
    // ---------------------------------------------------------

    protected final Command flywheelsOn() {

        return instant(flywheels, () -> {

            if (!flywheels.isOn()) {
                flywheels.start();
            }
        });
    }

    protected final Command flywheelsOff() {

        return instant(flywheels, () -> {

            if (flywheels.isOn()) {
                flywheels.stop();
            }
        });
    }

    // ---------------------------------------------------------
    // TURRET
    // ---------------------------------------------------------

    protected final Command turretHold() {
        return instant(turret, turret::hold);
    }

    protected final Command turretAimAtAngle(
            double angleDeg,
            double rateDegPerS
    ) {

        return instant(
                turret,
                () -> turret.aimAtAngle(
                        angleDeg,
                        rateDegPerS
                )
        );
    }

    protected final Command turretAimAtPoint(
            double targetX,
            double targetY
    ) {

        return new CommandBuilder()

                .setExecute(() -> {

                    Pose pose = follower.pose();

                    turret.aimAt(
                            pose.x(),
                            pose.y(),
                            pose.heading(),
                            0.0,
                            0.0,
                            0.0,
                            targetX,
                            targetY
                    );
                })

                .setDone(() -> false)

                .setEnd(condition -> turret.hold())

                .requiring(turret);
    }

    // ---------------------------------------------------------
    // DISTANCE-BASED SHOT REGRESSION
    // ---------------------------------------------------------

    protected final Command applyShotRegression() {

        return Commands.instant(() -> {

            Pose pose = follower.pose();

            FieldTargets.Cell cell =
                    FieldTargets.cellForHalf(
                            pose.y(),
                            FieldTargets.Cell.SOUTH
                    );

            double[] target =
                    FieldTargets.cellAimPoint(
                            alliance,
                            cell
                    );

            double distance = Math.hypot(
                    target[0] - pose.x(),
                    target[1] - pose.y()
            );

            // Calibration distance limits
            distance = Math.max(
                    20.2,
                    Math.min(72.56, distance)
            );

            // Hood regression
            double hoodPosition =
                    0.00160726 * distance + 0.71885753;

            // Flywheel regression
            double rpm =
                    9.91237085 * distance + 2784.8539;

            hoodPosition = Math.max(
                    Config.Servos.HOOD_MIN,
                    Math.min(
                            Config.Servos.HOOD_MAX,
                            hoodPosition
                    )
            );

            // Update both flywheel targets
            Config.Flywheel.LOWER_RPM = rpm;
            Config.Flywheel.UPPER_RPM = rpm;

            // Set hood
            hood.setPosition(hoodPosition);

            telemetry.addData("Regression Cell", cell);
            telemetry.addData("Regression Distance", distance);
            telemetry.addData("Regression RPM", rpm);
            telemetry.addData("Regression Hood", hoodPosition);

        }).requiring(flywheels, hood);
    }

    // ---------------------------------------------------------
    // SHOOTING
    // ---------------------------------------------------------

    protected final Command shoot() {

        AutoShot autoShot = new AutoShot();
        ShootSequence shootSequence = new ShootSequence();

        boolean[] pressPending = {true};
        boolean[] feeding = {false};
        boolean[] finished = {false};

        return new CommandBuilder()

                .setStart(() -> {

                    if (!flywheels.isOn()) {
                        flywheels.start();
                    }
                })

                .setExecute(() -> {

                    double nowS =
                            System.nanoTime() / 1e9;

                    boolean shooting = autoShot.update(
                            pressPending[0],
                            false,
                            feeding[0],
                            nowS
                    );

                    pressPending[0] = false;

                    ShootSequence.Output output =
                            shootSequence.update(
                                    shooting,
                                    flywheels.atSpeed(),
                                    nowS
                            );

                    if (output.flywheel && !flywheels.isOn()) {
                        flywheels.start();
                    }

                    if (output.gateOpen) {
                        gate.open();
                    } else {
                        gate.close();
                    }

                    if (output.feed) {
                        intake.in();
                    } else {
                        intake.idle();
                    }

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

    // ---------------------------------------------------------
    // INSTANT COMMAND HELPER
    // ---------------------------------------------------------

    private Command instant(
            Object requirement,
            Runnable action
    ) {

        return Commands.instant(action)
                .requiring(requirement);
    }
}