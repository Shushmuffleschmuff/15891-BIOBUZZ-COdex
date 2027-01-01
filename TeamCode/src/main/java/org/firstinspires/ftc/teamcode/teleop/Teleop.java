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
 * Start in your alliance's RIGHT corner, back and right side against the walls.
 * At start the turret turns left to the goal by itself.
 *
 * Before start:
 * D-pad left = RED, right = BLUE.
 * Hold X = turret is pointing straight ahead now.
 *
 * Gamepad 1 sticks  drive (left) and turn (right)
 * Left trigger      hold to shoot
 * Right trigger     hold for intake
 * Gamepad 1 LB      hold for outtake
 * Gamepad 2 LB/RB   move the turret aim left / right one step
 * Gamepad 2 Y       one automatic shot
 * A / B             flower bar / gate
 * Hold X            reset in your alliance's right cornery
 * Gamepad 1 D-pad up  fast / slow driving
 * D-pad down        flywheels on / off
 * D-pad right/left  flywheel RPM up / down
 *
 * Gamepad 2 RS      toggle turret aim direction by 180 degrees
 * Gamepad 2 LS      toggle distance regression on/off
 * Gamepad 2 D-pad up/down  raise/lower hood by one increment (when regression is off)
 *
 * If the Pinpoint is lost, the hub's IMU keeps the turret pointing
 * the same way on the field while the robot turns.
 *
 * There is no Pedro Follower here on purpose.
 */
@TeleOp(name = "BioBuzz TeleOp", group = "Competition")
public class Teleop extends OpMode {

    private static final double RESET_SETTLE_S = 0.1;
    private static final double TELEMETRY_EVERY_S = 0.1;
    private static final int RUMBLE_MS = 300;
    private static final double RETRY_PINPOINT_S = 0.5;

    // Turret pivot offset from the Pinpoint robot center, in robot coordinates.
    // +X is forward; +Y is left. The pivot is 2 inches forward and centered.
    private static final double TURRET_OFFSET_X_IN = 2.0;
    private static final double TURRET_OFFSET_Y_IN = 0.0;

    // Least-squares linear fits using the 9 distance / hood / RPM samples provided.
    // Distances are in inches. Results are clamped to the measured distance range.
    // Fit equations:
    // hood = 0.73618745 + 0.001286592 * distance
    // RPM  = 2416.034885 + 16.75366893 * distance
    private static final double CALIBRATION_MIN_DISTANCE = 35.9;
    private static final double CALIBRATION_MAX_DISTANCE = 82.2;
    private static final double HOOD_SLOPE = 0.001286591989;
    private static final double HOOD_INTERCEPT = 0.7361874466;
    private static final double RPM_SLOPE = 16.7536689274471;
    private static final double RPM_INTERCEPT = 2416.0348851243066;

    private List<LynxModule> hubs;

    private MecanumDrive drive;
    private Intake intake;
    private Gate gate;
    private Hood hood;
    private FlowerBar flowerBar;
    private Flywheels flywheels;
    private Turret turret;

    private static Alliance savedAlliance = Alliance.RED;

    private Localizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private String pinpointProblem = "";
    private Pose pose;

    private PoseSanity poseSanity;
    private AimSource aimSource;
    private HeadingLock headingLock;
    private BackupImu backupImu;

    private boolean imuFailed;
    private double nextPinpointS;

    private FieldTargets.Cell cell = FieldTargets.Cell.SOUTH;
    private boolean distanceCalibrationActive;
    private boolean regressionEnabled = true;
    private double calibrationDistance = Double.NaN;
    private double calibratedRpm = Double.NaN;
    private double manualLowerRpm;
    private double manualUpperRpm;
    private boolean aiming;
    private double settleUntilS;

    private TeleopControls controls;
    private TeleopControls.Actions actions;

    private boolean turretZeroed;

    private LoopTimer loopTimer;
    private double nowS;
    private double nextTelemetryS;

    // Edge detection: one adjustment per button press.
    private boolean previousAimFlipButton = false;
    private boolean previousRegressionButton = false;
    private boolean previousHoodUpButton = false;
    private boolean previousHoodDownButton = false;

    @Override
    public void init() {

        hubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(
                    LynxModule.BulkCachingMode.MANUAL
            );
        }

        HubReconnect.check(hubs);

        telemetry.setMsTransmissionInterval(
                (int) (TELEMETRY_EVERY_S * 1000)
        );

        drive = new MecanumDrive(hardwareMap);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        hood = new Hood(hardwareMap);
        flowerBar = new FlowerBar(hardwareMap);
        flywheels = new Flywheels(hardwareMap);
        turret = new Turret(hardwareMap);

        manualLowerRpm = Config.Flywheel.LOWER_RPM;
        manualUpperRpm = Config.Flywheel.UPPER_RPM;
        controls = new TeleopControls(savedAlliance);

        loopTimer = new LoopTimer();

        poseSanity = new PoseSanity(
                Config.Drive.MAX_SPEED_IN_PER_S
        );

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

        actions = controls.duringInit(
                readPad(gamepad1),
                readPad(gamepad2),
                nowS
        );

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

        if (telemetryIsDue()) {
            showInitTelemetry();
        }
    }

    @Override
    public void start() {

        controls.start(
                readPad(gamepad1),
                readPad(gamepad2)
        );

        loopTimer = new LoopTimer();

        flywheels.start();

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
        updateDistanceCalibration();
        if (telemetryIsDue()) {
            showTelemetry();
        }
    }

    @Override
    public void stop() {
        if (drive != null) drive.stop();
        if (intake != null) intake.stop();
        if (flywheels != null) flywheels.stop();
        if (turret != null) turret.stop();
    }

    private void beginLoop() {
        nowS = System.nanoTime() / 1e9;
        loopTimer.update(nowS);
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        HubReconnect.check(hubs);
    }

    private void readButtons() {
        actions = controls.whileRunning(
                readPad(gamepad1),
                readPad(gamepad2),
                flywheels.atSpeed(),
                nowS
        );

        // Gamepad 2 left stick button toggles the distance regression on/off.
        boolean regressionPressed = gamepad2.left_stick_button;
        if (regressionPressed && !previousRegressionButton) {
            regressionEnabled = !regressionEnabled;
            gamepad2.rumbleBlips(2);
        }
        previousRegressionButton = regressionPressed;

        boolean flipPressed = gamepad2.right_stick_button;
        if (flipPressed && !previousAimFlipButton) {
            turret.toggleAimDirection();
            gamepad2.rumbleBlips(1);
        }
        previousAimFlipButton = flipPressed;
        boolean hoodUpPressed = gamepad2.dpad_up;
        boolean hoodDownPressed = gamepad2.dpad_down;

        // Manual hood adjustment.
        if (!distanceCalibrationActive) {
            if (hoodUpPressed && !previousHoodUpButton) {
                hood.increase();
                gamepad2.rumbleBlips(1);
            }

            if (hoodDownPressed && !previousHoodDownButton) {
                hood.decrease();
                gamepad2.rumbleBlips(1);
            }
        }

        previousHoodUpButton = hoodUpPressed;
        previousHoodDownButton = hoodDownPressed;
    }

    private void drive() {

        drive.drive(
                actions.strafe,
                actions.forward,
                actions.turn
        );
    }

    private void shoot() {
        // Manual flywheel RPM adjustment.
        if (!distanceCalibrationActive && actions.rpmSteps != 0) {
            TeleopControls.changeRpm(actions.rpmSteps);
            manualLowerRpm = Config.Flywheel.LOWER_RPM;
            manualUpperRpm = Config.Flywheel.UPPER_RPM;
        }
        if (actions.flywheelsOn != flywheels.isOn()) {
            flywheels.toggle();
        }
        if (actions.gateOpen != gate.isOpen()) {
            gate.toggle();
        }
        gate.update();
        runIntake(actions.intake);
    }
    /**
     * Applies the RED distance regression when Pinpoint localization is trusted.
     * BLUE alliance and unavailable Pinpoint localization use the manual settings.
     */
    private void updateDistanceCalibration() {
        boolean canCalibrate = regressionEnabled
                && controls != null
                && controls.alliance() == Alliance.RED
                && pose != null
                && aimSource != null
                && aimSource.state() == AimSource.State.PINPOINT
                && isFinite(pose.x())
                && isFinite(pose.y());

        if (!canCalibrate) {
            if (distanceCalibrationActive) {
                Config.Flywheel.LOWER_RPM = manualLowerRpm;
                Config.Flywheel.UPPER_RPM = manualUpperRpm;
            }
            distanceCalibrationActive = false;
            calibrationDistance = Double.NaN;
            calibratedRpm = Double.NaN;
            return;
        }

        cell = FieldTargets.cellForHalf(pose.y(), cell);
        double turretX = turretFieldX();
        double turretY = turretFieldY();
        calibrationDistance = FieldTargets.distanceIn(
                turretX, turretY, Alliance.RED, cell
        );

        double fitDistance = Math.max(
                CALIBRATION_MIN_DISTANCE,
                Math.min(CALIBRATION_MAX_DISTANCE, calibrationDistance)
        );
        double hoodPosition = HOOD_INTERCEPT + HOOD_SLOPE * fitDistance;
        calibratedRpm = RPM_INTERCEPT + RPM_SLOPE * fitDistance;

        hood.setPosition(Math.max(
                Config.Servos.HOOD_MIN,
                Math.min(Config.Servos.HOOD_MAX, hoodPosition)
        ));
        Config.Flywheel.LOWER_RPM = calibratedRpm;
        Config.Flywheel.UPPER_RPM = calibratedRpm;
        distanceCalibrationActive = true;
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
        if (actions.toggleFlowerBar) {
            flowerBar.toggle();
        }
        flowerBar.update();
        hood.update();
    }

    /**
     * Reads the Pinpoint once.
     * If that fails the robot still drives and shoots.
     */
    private void updatePose() {
        pose = null;
        if (localizer == null) return;
        boolean lost =
                aimSource.state() == AimSource.State.BACKUP;
        if (lost && nowS < nextPinpointS) return;
        nextPinpointS = nowS + RETRY_PINPOINT_S;
        try {

            localizer.update();
            GoBildaPinpointDriver.DeviceStatus status =
                    pinpoint.getDeviceStatus();
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                pose = localizer.pose();
                pinpointProblem = "";
            } else {
                pinpointProblem =
                        "Pinpoint " + status + ": backup aiming";
            }
        } catch (RuntimeException e) {
            pinpointProblem =
                    "Pinpoint not answering: backup aiming";
        }
    }

    /**
     * Resets the position, not the turret's zero.
     */
    private void reset() {
        boolean backup =
                aimSource.state() == AimSource.State.BACKUP;
        if (actions.reset) {

            turret.resetController();
            if (!backup && moveToResetCorner()) {
                usePinpoint();
            } else {
                lockOntoHiveAhead();
            }
        } else if (actions.returnToPinpoint && backup) {
            returnToPinpoint();
        }
    }

    private void returnToPinpoint() {
        if (localizer == null) return;
        try {
            Constants.sendPinpointSettings(pinpoint);
        } catch (RuntimeException e) {
            return;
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

    /**
     * Backup reset:
     * The driver has turned the whole robot to face the hive.
     */
    private void lockOntoHiveAhead() {
        aimSource.useBackup();
        headingLock.clear();
        turret.aimAtAngle(0.0, 0.0);
        gamepad1.rumbleBlips(2);
        gamepad2.rumbleBlips(2);
    }

    private void aim() {
        aiming = false;
        boolean poseGood = poseIsGood();
        AimSource.State source =
                aimSource.update(poseGood, nowS);
        if (poseGood && source == AimSource.State.PINPOINT) {
            headingLock.clear();
            aimAtCell();
            aiming = true;
        } else {
            aimByHeading();
        }
        if (actions.turretSteps != 0) {
            turret.nudge(
                    actions.turretSteps
                            * Config.Turret.NUDGE_DEG
            );
        }

        turret.update();
    }

    // ---- Helpers ----

    private void connectPinpoint() {
        try {
            localizer = Constants.createLocalizer(hardwareMap);
            pinpoint = hardwareMap.get(
                    GoBildaPinpointDriver.class,
                    Config.Names.PINPOINT
            );

        } catch (RuntimeException e) {
            localizer = null;
            pinpointProblem =
                    "Pinpoint missing: backup aiming";
        }
    }

    private boolean moveToResetCorner() {
        if (localizer == null) return false;
        Alliance alliance = controls.alliance();
        Pose corner = new Pose(
                ResetCorner.x(alliance),
                ResetCorner.y(alliance),
                ResetCorner.headingRad(alliance)
        );

        try {
            localizer.setPose(corner);
            // Update telemetry and aiming immediately to the reset pose.
            // updatePose() will resume live Pinpoint localization next loop.
            pose = corner;
            poseSanity.reset();
            settleUntilS = nowS + RESET_SETTLE_S;

            if (pinpoint.getDeviceStatus()
                    != GoBildaPinpointDriver.DeviceStatus.READY) {
                return false;
            }

        } catch (RuntimeException e) {

            pinpointProblem =
                    "Pinpoint not answering: backup aiming";

            return false;
        }

        return true;
    }

    /**
     * Backup: keep the turret pointing the same way on the field
     * using the hub IMU.
     */
    private void aimByHeading() {

        double heading = backupImu.headingDeg();

        imuFailed = !isFinite(heading);

        if (imuFailed) {

            turret.hold();

            return;
        }

        if (!headingLock.isLocked()) {

            headingLock.lock(
                    heading,
                    turret.aimDeg(),
                    nowS
            );
        }

        headingLock.update(heading, nowS);

        turret.aimAtAngle(
                headingLock.turretDeg(),
                headingLock.turretRateDegPerS()
        );

        aiming = true;
    }

    /**
     * Without a Pinpoint:
     * point at the goal as seen from the corner.
     */
    private void aimFromResetCorner() {

        Alliance alliance = controls.alliance();

        double y = ResetCorner.y(alliance);

        cell = FieldTargets.cellForHalf(y, cell);

        double[] target =
                FieldTargets.cellAimPoint(alliance, cell);

        turret.aimAt(
                ResetCorner.x(alliance),
                y,
                ResetCorner.headingRad(alliance),
                0.0,
                0.0,
                0.0,
                target[0],
                target[1]
        );
    }

    private boolean poseIsGood() {

        if (pose == null) return false;

        if (nowS < settleUntilS) {
            poseSanity.reset();
        }

        return isFinite(pose.x())
                && isFinite(pose.y())
                && isFinite(pose.heading())
                && poseSanity.check(
                pose.x(),
                pose.y(),
                nowS
        );
    }

    private void aimAtCell() {

        cell = FieldTargets.cellForHalf(pose.y(), cell);

        double[] target =
                FieldTargets.cellAimPoint(
                        controls.alliance(),
                        cell
                );

        Velocity v = localizer.velocity();

        boolean speedKnown =
                isFinite(v.vx)
                        && isFinite(v.vy)
                        && isFinite(v.omega);

        turret.aimAt(
                pose.x(),
                pose.y(),
                pose.heading(),

                speedKnown ? v.vx : 0.0,
                speedKnown ? v.vy : 0.0,
                speedKnown ? v.omega : 0.0,

                target[0],
                target[1]
        );
    }

    /**
     * Returns the turret pivot position in field coordinates. The Pinpoint pose
     * represents the robot center, so rotate the robot-frame offset by heading.
     */
    private double turretFieldX() {
        double heading = pose.heading();
        return pose.x()
                + TURRET_OFFSET_X_IN * Math.cos(heading)
                - TURRET_OFFSET_Y_IN * Math.sin(heading);
    }

    private double turretFieldY() {
        double heading = pose.heading();
        return pose.y()
                + TURRET_OFFSET_X_IN * Math.sin(heading)
                + TURRET_OFFSET_Y_IN * Math.cos(heading);
    }

    private static boolean isFinite(double value) {

        return !Double.isNaN(value)
                && !Double.isInfinite(value);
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

        telemetry.addLine(
                "=====  " + controls.alliance() + " ALLIANCE  ====="
        );

        telemetry.addLine("D-pad left = RED, right = BLUE");

        telemetry.addLine(
                "Put the robot in your RIGHT corner, facing the field"
        );

        telemetry.addData(
                "Turret angle",
                "%.1f deg (straight = 0, left = up)",
                turret.angleDeg()
        );

        telemetry.addData(
                "Backup IMU",
                backupImu.isAvailable()
                        ? String.format(
                        "%.1f deg (turn robot left = up)",
                        backupImu.headingDeg()
                )
                        : "MISSING"
        );

        telemetry.addLine(
                turretZeroed
                        ? "Turret zeroed with X"
                        : "If straight is not 0: straighten it, then hold X"
        );

        showPose();
        showWarnings();

        telemetry.update();
    }

    /**
     * Driver Station telemetry.
     */
    private void showTelemetry() {

        showPose();
        showGoalDistance();

        // Both motors turn one flywheel, and the lower motor's encoder measures it.
        telemetry.addData(
                "Shooter RPM",
                "%.0f / %.0f  %s",
                flywheels.lowerRpm(),
                Config.Flywheel.LOWER_RPM,
                flywheels.lowerState()
        );

        // The position the code asks for. The servos cannot report where they really are.
        telemetry.addData(
                "Hood servo",
                hood.isAvailable()
                        ? String.format("%.3f", hood.position())
                        : "MISSING"
        );

        telemetry.addData(
                "Distance regression",
                !regressionEnabled
                        ? "OFF (Gamepad 2 left stick button)"
                        : distanceCalibrationActive
                        ? String.format("ON: %.1f in -> %.0f RPM", calibrationDistance, calibratedRpm)
                        : "ON, but using MANUAL (RED Pinpoint required)"
        );

        telemetry.addData(
                "Alliance",
                controls.alliance()
        );

        telemetry.addData(
                "Drive",
                controls.isFast() ? "FAST" : "SLOW"
        );

        telemetry.addData(
                "Shoot",
                controls.shootState()
        );

        telemetry.addData(
                "Intake",
                actions.intake
        );

        telemetry.addData(
                "Flywheels",
                flywheelStatus()
        );

        telemetry.addData(
                "Turret",
                "%s  %.1f/%.1f deg  %s",
                turret.mode(),
                turret.angleDeg(),
                turret.targetDeg(),
                aimStatus()
        );

        // New: show whether the 180-degree flip is active.
        telemetry.addData(
                "Aim direction",
                turret.isAimFlipped()
                        ? "REVERSED (180)"
                        : "NORMAL (0)"
        );

        telemetry.addData(
                "Aim source",
                aimSource.state() == AimSource.State.PINPOINT
                        ? "PINPOINT"
                        : imuFailed
                        ? "NONE: turret only holds its angle"
                        : "BACKUP: face the hive, hold X. (2 s in corner = Pinpoint)"
        );

        // Which goal of our own hive. It switches when the robot crosses the middle (Y = 0).
        telemetry.addData(
                "Goal",
                aimSource.state() == AimSource.State.PINPOINT
                        ? cell + " (switches when Pose Y crosses 0)"
                        : "CANNOT SWITCH: no Pinpoint position"
        );

        telemetry.addData(
                "Turret nudge",
                "%.0f deg",
                turret.nudgeDeg()
        );

        telemetry.addData(
                "Gate",
                gate.isOpen() ? "OPEN" : "CLOSED"
        );

        telemetry.addData(
                "Loop",
                "%.1f ms average, %.1f ms worst",
                loopTimer.averageMs(),
                loopTimer.worstMs()
        );

        showWarnings();

        telemetry.update();

        sendGraphs();
    }

    private void sendGraphs() {
        boolean on = flywheels.isOn();
        PanelsGraphs.send(
                flywheels.lowerRpm(),
                on ? Config.Flywheel.LOWER_RPM : 0.0,

                flywheels.upperRpm(),
                on ? Config.Flywheel.UPPER_RPM : 0.0,

                turret.angleDeg(),
                turret.targetDeg()
        );
    }

    private String flywheelStatus() {

        if (!flywheels.isOn()) return "OFF";

        return flywheels.atSpeed()
                ? "READY"
                : "spinning up";
    }

    private String aimStatus() {

        if (!turret.fault().isEmpty()) {
            return "FAULT: " + turret.fault();
        }

        if (!aiming) return "not aiming";

        if (!turret.targetReachable()) {
            return "UNREACHABLE";
        }

        return turret.onTarget()
                ? "ON TARGET"
                : "moving";
    }

    private void showPose() {

        if (pose == null) {

            telemetry.addData("Pose", "none");

        } else {

            telemetry.addData(
                    "Pose",
                    "%.1f, %.1f in  %.0f deg",
                    pose.x(),
                    pose.y(),
                    Math.toDegrees(pose.heading())
            );
        }
    }

    /** Needs a trusted Pinpoint position. Backup aiming does not know where the robot is. */
    private void showGoalDistance() {

        if (pose == null || aimSource.state() != AimSource.State.PINPOINT) {
            telemetry.addData("Goal distance", "unknown: no Pinpoint position");
            return;
        }

        double turretX = turretFieldX();
        double turretY = turretFieldY();

        telemetry.addData(
                "Turret pivot position",
                "%.1f, %.1f in",
                turretX,
                turretY
        );

        telemetry.addData(
                "Goal distance (from turret)",
                "%.1f in",
                FieldTargets.distanceIn(
                        turretX,
                        turretY,
                        controls.alliance(),
                        cell
                )
        );
    }

    private void showWarnings() {

        StringBuilder warnings = new StringBuilder();

        warnIf(
                warnings,
                !drive.isAvailable(),
                "drive motor missing, driving off"
        );

        warnIf(
                warnings,
                !turret.isAvailable(),
                "no turret"
        );

        warnIf(
                warnings,
                !flywheels.isAvailable(),
                "no flywheels"
        );

        warnIf(
                warnings,
                !flywheels.fault().isEmpty(),
                flywheels.fault()
        );

        warnIf(
                warnings,
                flywheels.lowerState() == FlywheelControl.State.FAULT
                        || flywheels.upperState() == FlywheelControl.State.FAULT,
                "D-pad down twice to retry the flywheels"
        );

        warnIf(
                warnings,
                !backupImu.isAvailable(),
                "no backup IMU"
        );

        warnIf(
                warnings,
                !intake.isAvailable(),
                "no intake"
        );

        warnIf(
                warnings,
                !gate.isAvailable(),
                "no gate"
        );

        warnIf(
                warnings,
                !hood.isAvailable(),
                "hood servo missing"
        );

        warnIf(
                warnings,
                !flowerBar.isAvailable(),
                "flower bar servo missing"
        );

        warnIf(
                warnings,
                !pinpointProblem.isEmpty(),
                pinpointProblem
        );

        warnIf(
                warnings,
                !poseSanity.fault().isEmpty(),
                poseSanity.fault() + ": backup aiming"
        );

        warnIf(
                warnings,
                !Constants.PINPOINT_TUNED,
                "Pinpoint not tuned"
        );

        if (warnings.length() > 0) {
            telemetry.addData(
                    "WARNINGS",
                    warnings.toString()
            );
        }
    }

    private static void warnIf(
            StringBuilder warnings,
            boolean problem,
            String message
    ) {

        if (!problem) return;

        if (warnings.length() > 0) {
            warnings.append("; ");
        }

        warnings.append(message);
    }
}
