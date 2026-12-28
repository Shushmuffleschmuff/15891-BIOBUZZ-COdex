package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.aim.Alliance;
import org.firstinspires.ftc.teamcode.aim.AimSource;
import org.firstinspires.ftc.teamcode.aim.FieldTargets;
import org.firstinspires.ftc.teamcode.aim.HeadingLock;
import org.firstinspires.ftc.teamcode.aim.PoseSanity;
import org.firstinspires.ftc.teamcode.aim.ResetCorner;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.BackupImu;
import org.firstinspires.ftc.teamcode.subsystems.FlowerBar;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelControl;
import org.firstinspires.ftc.teamcode.subsystems.Flywheels;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.HubReconnect;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.teleop.TeleopControls.IntakeState;
import org.firstinspires.ftc.teamcode.utilities.PanelsGraphs;

import java.util.List;

/**
 * Match TeleOp. Mechanism buttons work on either gamepad.
 *
 * Start in your alliance's RIGHT corner, back and right side against the walls. At start the turret
 * turns left to the goal by itself. The first INIT after turning the robot on needs the turret
 * pointing straight ahead.
 * Before start: d-pad left = RED, right = BLUE. Hold X = turret is pointing straight ahead now.
 *
 * Gamepad 1 sticks  drive (left) and turn (right)
 * Left trigger      hold to shoot
 * Right trigger     hold for intake
 * Gamepad 1 LB      hold for outtake
 * Gamepad 2 LB/RB   move the turret aim left / right one step
 * Gamepad 2 Y       one automatic shot: open gate, feed, close gate (Y again cancels)
 * A / B             flower bar / gate
 * Hold X            reset in your alliance's right corner; the turret turns to the goal
 * Gamepad 1 D-pad up  fast / slow driving
 * D-pad down        flywheels on / off
 * D-pad right/left  flywheel RPM up / down
 *
 * If the Pinpoint is lost, the hub's IMU keeps the turret pointing the same way on the field while
 * the robot turns. Then: face the hive and hold X to point the turret straight ahead and lock it
 * there. To go back to the Pinpoint, hold X for 2 seconds in the corner.
 *
 * The button rules are in TeleopControls. The numbers are in Config.
 * There is no Pedro Follower here on purpose: it would also drive the wheels and turn on braking.
 */
@TeleOp(name = "BioBuzz TeleOp", group = "Competition")
public class Teleop extends OpMode {
    /** The Pinpoint can send one old position just after a reset, so jumps are allowed this long. */
    private static final double RESET_SETTLE_S = 0.1;
    /** Sending telemetry is slow, so it goes out about 10 times a second, not every loop. */
    private static final double TELEMETRY_EVERY_S = 0.1;
    private static final int RUMBLE_MS = 300;
    /** With the Pinpoint lost, look for it only this often: failed reads are slow. */
    private static final double RETRY_PINPOINT_S = 0.5;

    private List<LynxModule> hubs;
    private MecanumDrive drive;
    private Intake intake;
    private Gate gate;
    private Hood hood;
    private FlowerBar flowerBar;
    private Flywheels flywheels;
    private Turret turret;

    /** Kept between OpModes, so restarting mid-match does not go back to RED. */
    private static Alliance savedAlliance = Alliance.RED;

    private Localizer localizer; // null when the Pinpoint is missing
    private GoBildaPinpointDriver pinpoint; // the same device, for its status
    private String pinpointProblem = "";
    private Pose pose; // null when there is no position this loop
    private PoseSanity poseSanity;
    private AimSource aimSource;
    private HeadingLock headingLock;
    private BackupImu backupImu;
    private boolean imuFailed;
    private double nextPinpointS;
    private FieldTargets.Cell cell = FieldTargets.Cell.SOUTH;
    private boolean aiming;
    private double settleUntilS;

    private TeleopControls controls;
    private TeleopControls.Actions actions;
    private boolean turretZeroed;
    private LoopTimer loopTimer;
    private double nowS;
    private double nextTelemetryS;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        HubReconnect.check(hubs); // before anything reads an encoder
        telemetry.setMsTransmissionInterval((int) (TELEMETRY_EVERY_S * 1000));

        drive = new MecanumDrive(hardwareMap);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        hood = new Hood(hardwareMap);
        flowerBar = new FlowerBar(hardwareMap);
        flywheels = new Flywheels(hardwareMap);
        turret = new Turret(hardwareMap);

        controls = new TeleopControls(savedAlliance);
        loopTimer = new LoopTimer();
        poseSanity = new PoseSanity(Config.Drive.MAX_SPEED_IN_PER_S);
        aimSource = new AimSource();
        headingLock = new HeadingLock();
        backupImu = new BackupImu(hardwareMap);
        connectPinpoint();
        beginLoop();
        moveToResetCorner();
    }

    @Override
    public void init_loop() {
        beginLoop();
        actions = controls.duringInit(readPad(gamepad1), readPad(gamepad2), nowS);
        updatePose();
        if (actions.allianceChanged) {
            savedAlliance = controls.alliance();
            moveToResetCorner();
        }
        if (actions.zeroTurret) {
            turret.zeroHere();
            turretZeroed = true;
            rumble();
        }
        turret.readAngleOnly();
        if (telemetryIsDue()) showInitTelemetry();
    }

    @Override
    public void start() {
        controls.start(readPad(gamepad1), readPad(gamepad2));
        loopTimer = new LoopTimer();
        flywheels.start();
        // The robot starts in the corner, so this is a reset without the button.
        headingLock.clear();
        if (moveToResetCorner()) {
            aimSource.usePinpoint();
        } else {
            aimSource.useBackup();
            aimFromResetCorner();
        }
    }

    @Override
    public void loop() {
        beginLoop();
        flywheels.update();
        readButtons();
        drive();
        shoot();
        moveServos();
        updatePose();
        reset();
        aim();
        if (telemetryIsDue()) showTelemetry();
    }

    @Override
    public void stop() {
        // A part is null if init failed before reaching it.
        if (drive != null) drive.stop();
        if (intake != null) intake.stop();
        if (flywheels != null) flywheels.stop();
        if (turret != null) turret.stop();
    }

    // ---- Steps of loop() ----

    /** Reads the clock and lets each hub do one fresh read of all its motors for this loop. */
    private void beginLoop() {
        nowS = System.nanoTime() / 1e9;
        loopTimer.update(nowS);
        for (LynxModule hub : hubs) hub.clearBulkCache();
        HubReconnect.check(hubs);
    }

    private void readButtons() {
        actions = controls.whileRunning(
                readPad(gamepad1), readPad(gamepad2), flywheels.atSpeed(), nowS);
    }

    private void drive() {
        drive.drive(actions.strafe, actions.forward, actions.turn);
    }

    /** Flywheels, gate and intake. TeleopControls has already decided who wins. */
    private void shoot() {
        TeleopControls.changeRpm(actions.rpmSteps); // flywheels.update() applies it next loop
        if (actions.flywheelsOn != flywheels.isOn()) flywheels.toggle();

        if (actions.gateOpen != gate.isOpen()) gate.toggle();
        gate.update();

        runIntake(actions.intake);
    }

    private void runIntake(IntakeState wanted) {
        switch (wanted) {
            case IN:
            case FEEDING:
                intake.in();
                break;
            case OUT:
                intake.out();
                break;
            case STOPPED:
                intake.idle();
                break;
        }
    }

    private void moveServos() {
        if (actions.toggleFlowerBar) flowerBar.toggle();
        flowerBar.update();
        hood.update();
    }

    /** Reads the Pinpoint once. If that fails the robot still drives and shoots. */
    private void updatePose() {
        pose = null;
        if (localizer == null) return;
        boolean lost = aimSource.state() == AimSource.State.BACKUP;
        if (lost && nowS < nextPinpointS) return;
        nextPinpointS = nowS + RETRY_PINPOINT_S;
        try {
            localizer.update();
            // An unplugged Pinpoint gives old or zero numbers, not an error. Only trust READY.
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                pose = localizer.pose();
                pinpointProblem = "";
            } else {
                pinpointProblem = "Pinpoint " + status + ": backup aiming";
            }
        } catch (RuntimeException e) {
            pinpointProblem = "Pinpoint not answering: backup aiming";
        }
    }

    /** Resets the position, not the turret's zero: the turret is usually not straight ahead now. */
    private void reset() {
        boolean backup = aimSource.state() == AimSource.State.BACKUP;
        if (actions.reset) {
            turret.resetController();
            if (!backup && moveToResetCorner()) usePinpoint();
            else lockOntoHiveAhead();
        } else if (actions.returnToPinpoint && backup) {
            returnToPinpoint();
        }
    }

    /** It may have lost power, so it needs its settings again before its position. */
    private void returnToPinpoint() {
        if (localizer == null) return;
        try {
            Constants.sendPinpointSettings(pinpoint);
        } catch (RuntimeException e) {
            return; // stay on the backup
        }
        if (!moveToResetCorner()) return;
        turret.resetController();
        usePinpoint();
    }

    private void usePinpoint() {
        aimSource.usePinpoint();
        headingLock.clear();
        rumble();
    }

    /** Backup reset: the driver has turned the whole robot to face the hive. */
    private void lockOntoHiveAhead() {
        aimSource.useBackup();
        headingLock.clear();
        turret.aimAtAngle(0.0, 0.0); // aimByHeading() locks this angle
        gamepad1.rumbleBlips(2);
        gamepad2.rumbleBlips(2);
    }

    private void aim() {
        aiming = false;
        boolean poseGood = poseIsGood();
        AimSource.State source = aimSource.update(poseGood, nowS);
        if (poseGood && source == AimSource.State.PINPOINT) {
            headingLock.clear();
            aimAtCell();
            aiming = true;
        } else {
            aimByHeading(); // from the very first missed reading, so no turning is lost
        }
        if (actions.turretSteps != 0) turret.nudge(actions.turretSteps * Config.Turret.NUDGE_DEG);
        turret.update();
    }

    // ---- Helpers ----

    /** Takes about half a second and needs the robot still, so only init may call it. */
    private void connectPinpoint() {
        try {
            localizer = Constants.createLocalizer(hardwareMap);
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Config.Names.PINPOINT);
        } catch (RuntimeException e) {
            localizer = null;
            pinpointProblem = "Pinpoint missing: backup aiming";
        }
    }

    /** Tells the Pinpoint the robot is in the right corner of its alliance. False if it is not READY. */
    private boolean moveToResetCorner() {
        if (localizer == null) return false;
        Alliance alliance = controls.alliance();
        Pose corner = new Pose(ResetCorner.x(alliance), ResetCorner.y(alliance),
                ResetCorner.headingRad(alliance));
        try {
            localizer.setPose(corner);
            // The next reading may jump to the corner, even if the check below says no.
            poseSanity.reset();
            settleUntilS = nowS + RESET_SETTLE_S;
            if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return false;
        } catch (RuntimeException e) {
            pinpointProblem = "Pinpoint not answering: backup aiming";
            return false;
        }
        pose = corner;
        return true;
    }

    /** Backup: keep the turret pointing the same way on the field using the hub IMU. */
    private void aimByHeading() {
        double heading = backupImu.headingDeg();
        imuFailed = !isFinite(heading);
        if (imuFailed) {
            turret.hold();
            return;
        }
        if (!headingLock.isLocked()) headingLock.lock(heading, turret.aimDeg(), nowS);
        headingLock.update(heading, nowS);
        turret.aimAtAngle(headingLock.turretDeg(), headingLock.turretRateDegPerS());
        aiming = true;
    }

    /** Without a Pinpoint: point at the goal as seen from the corner. aimByHeading() keeps it there. */
    private void aimFromResetCorner() {
        Alliance alliance = controls.alliance();
        double y = ResetCorner.y(alliance);
        cell = FieldTargets.cellForHalf(y, cell);
        double[] target = FieldTargets.cellAimPoint(alliance, cell);
        turret.aimAt(ResetCorner.x(alliance), y, ResetCorner.headingRad(alliance),
                0.0, 0.0, 0.0, target[0], target[1]);
    }

    private boolean poseIsGood() {
        if (pose == null) return false;
        if (nowS < settleUntilS) poseSanity.reset();
        return isFinite(pose.x()) && isFinite(pose.y()) && isFinite(pose.heading())
                && poseSanity.check(pose.x(), pose.y(), nowS);
    }

    private void aimAtCell() {
        cell = FieldTargets.cellForHalf(pose.y(), cell);
        double[] target = FieldTargets.cellAimPoint(controls.alliance(), cell);

        // Pedro's Pinpoint velocity is already in the field frame: in/s and rad/s.
        Velocity v = localizer.velocity();
        boolean speedKnown = isFinite(v.vx) && isFinite(v.vy) && isFinite(v.omega);
        turret.aimAt(pose.x(), pose.y(), pose.heading(),
                speedKnown ? v.vx : 0.0, speedKnown ? v.vy : 0.0, speedKnown ? v.omega : 0.0,
                target[0], target[1]);
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    private void rumble() {
        gamepad1.rumble(RUMBLE_MS);
        gamepad2.rumble(RUMBLE_MS);
    }

    private static Pad readPad(Gamepad gamepad) {
        Pad pad = new Pad();
        pad.leftStickX = gamepad.left_stick_x;
        pad.leftStickY = gamepad.left_stick_y;
        pad.rightStickX = gamepad.right_stick_x;
        pad.leftTrigger = gamepad.left_trigger;
        pad.rightTrigger = gamepad.right_trigger;
        pad.a = gamepad.a;
        pad.b = gamepad.b;
        pad.x = gamepad.x;
        pad.y = gamepad.y;
        pad.start = gamepad.start;
        pad.leftBumper = gamepad.left_bumper;
        pad.rightBumper = gamepad.right_bumper;
        pad.dpadUp = gamepad.dpad_up;
        pad.dpadDown = gamepad.dpad_down;
        pad.dpadLeft = gamepad.dpad_left;
        pad.dpadRight = gamepad.dpad_right;
        return pad;
    }

    // ---- Telemetry ----

    private boolean telemetryIsDue() {
        if (nowS < nextTelemetryS) return false;
        nextTelemetryS = nowS + TELEMETRY_EVERY_S;
        return true;
    }

    private void showInitTelemetry() {
        telemetry.addLine("=====  " + controls.alliance() + " ALLIANCE  =====");
        telemetry.addLine("D-pad left = RED, right = BLUE");
        telemetry.addLine("Put the robot in your RIGHT corner, facing the field");
        telemetry.addData("Turret angle", "%.1f deg (straight = 0, left = up)",
                turret.angleDeg());
        telemetry.addData("Backup IMU", backupImu.isAvailable()
                ? String.format("%.1f deg (turn robot left = up)", backupImu.headingDeg()) : "MISSING");
        telemetry.addLine(turretZeroed ? "Turret zeroed with X"
                : "If straight is not 0: straighten it, then hold X");
        showPose();
        showWarnings();
        telemetry.update();
    }

    /** Driver Station text, then the same key numbers to the Panels graphs. */
    private void showTelemetry() {
        telemetry.addData("Alliance", controls.alliance());
        telemetry.addData("Drive", controls.isFast() ? "FAST" : "SLOW");
        telemetry.addData("Shoot", controls.shootState());
        telemetry.addData("Intake", actions.intake);
        telemetry.addData("Flywheels", flywheelStatus());
        telemetry.addData("Lower RPM", "%.0f/%.0f  %s",
                flywheels.lowerRpm(), Config.Flywheel.LOWER_RPM, flywheels.lowerState());
        telemetry.addData("Upper RPM", "%.0f/%.0f  %s",
                flywheels.upperRpm(), Config.Flywheel.UPPER_RPM, flywheels.upperState());
        telemetry.addData("Turret", "%s  %.1f/%.1f deg  %s",
                turret.mode(), turret.angleDeg(), turret.targetDeg(), aimStatus());
        telemetry.addData("Aim source", aimSource.state() == AimSource.State.PINPOINT ? "PINPOINT"
                : imuFailed ? "NONE: turret only holds its angle"
                : "BACKUP: face the hive, hold X. (2 s in corner = Pinpoint)");
        telemetry.addData("Turret nudge", "%.0f deg", turret.nudgeDeg());
        telemetry.addData("Gate", gate.isOpen() ? "OPEN" : "CLOSED");
        telemetry.addData("Hood", "%.2f", hood.position());
        showPose();
        telemetry.addData("Loop", "%.1f ms average, %.1f ms worst",
                loopTimer.averageMs(), loopTimer.worstMs());
        showWarnings();
        telemetry.update();
        sendGraphs();
    }

    private void sendGraphs() {
        boolean on = flywheels.isOn();
        PanelsGraphs.send(
                flywheels.lowerRpm(), on ? Config.Flywheel.LOWER_RPM : 0.0,
                flywheels.upperRpm(), on ? Config.Flywheel.UPPER_RPM : 0.0,
                turret.angleDeg(), turret.targetDeg());
    }

    private String flywheelStatus() {
        if (!flywheels.isOn()) return "OFF";
        return flywheels.atSpeed() ? "READY" : "spinning up";
    }

    private String aimStatus() {
        if (!turret.fault().isEmpty()) return "FAULT: " + turret.fault();
        if (!aiming) return "not aiming";
        if (!turret.targetReachable()) return "UNREACHABLE";
        return turret.onTarget() ? "ON TARGET" : "moving";
    }

    private void showPose() {
        if (pose == null) telemetry.addData("Pose", "none");
        else telemetry.addData("Pose", "%.1f, %.1f in  %.0f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    private void showWarnings() {
        StringBuilder warnings = new StringBuilder();
        warnIf(warnings, !drive.isAvailable(), "drive motor missing, driving off");
        warnIf(warnings, !turret.isAvailable(), "no turret");
        warnIf(warnings, !flywheels.isAvailable(), "no flywheels");
        warnIf(warnings, !flywheels.fault().isEmpty(), flywheels.fault());
        warnIf(warnings, flywheels.lowerState() == FlywheelControl.State.FAULT
                        || flywheels.upperState() == FlywheelControl.State.FAULT,
                "D-pad down twice to retry the flywheels");
        warnIf(warnings, !backupImu.isAvailable(), "no backup IMU");
        warnIf(warnings, !intake.isAvailable(), "no intake");
        warnIf(warnings, !gate.isAvailable(), "no gate");
        warnIf(warnings, !hood.isAvailable(), "hood servo missing");
        warnIf(warnings, !flowerBar.isAvailable(), "flower bar servo missing");
        warnIf(warnings, !pinpointProblem.isEmpty(), pinpointProblem);
        warnIf(warnings, !poseSanity.fault().isEmpty(), poseSanity.fault() + ": backup aiming");
        warnIf(warnings, !Constants.PINPOINT_TUNED, "Pinpoint not tuned");
        if (warnings.length() > 0) telemetry.addData("WARNINGS", warnings.toString());
    }

    private static void warnIf(StringBuilder warnings, boolean problem, String message) {
        if (!problem) return;
        if (warnings.length() > 0) warnings.append("; ");
        warnings.append(message);
    }
}
