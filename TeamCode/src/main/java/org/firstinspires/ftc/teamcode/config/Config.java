package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * The one place to change robot settings. TeleOp, autonomous and the test OpModes all
 * read these values, so an edit here applies everywhere after a rebuild.
 *
 * Contents, in order:
 *   1. Drivetrain         motor names, directions, driver speeds, coast/brake
 *   2. Shooters           names, directions, RPM targets, PIDF
 *   3. Intake             name, direction, power
 *   4. Turret             name, gearing, PID, limits
 *   5. Hood               servo names, positions, step size
 *   6. Flower bar         servo names, up/down positions
 *   7. Driver controls    trigger deadband, pose-reset corner
 *   8. Autonomous timing  waits used by TipsX2 and v2
 *
 * Kept elsewhere: Pedro path-following and odometry tuning (pedro/Constants.java) and
 * path coordinates (each autonomous file).
 */
public final class Config {
    private Config() { }

    // ===== 1. Drivetrain =====
    // Names and directions are also used by Pedro (pedro/Constants.java).
    public static final String FRONT_LEFT = "fl";
    public static final DcMotorSimple.Direction FL_DIRECTION = DcMotorSimple.Direction.REVERSE;

    public static final String FRONT_RIGHT = "fr";
    public static final DcMotorSimple.Direction FR_DIRECTION = DcMotorSimple.Direction.FORWARD;

    public static final String BACK_LEFT = "bl";
    public static final DcMotorSimple.Direction BL_DIRECTION = DcMotorSimple.Direction.REVERSE;

    public static final String BACK_RIGHT = "br";
    public static final DcMotorSimple.Direction BR_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // Driver speed multipliers: gamepad 1 D-pad up / down.
    public static final double DRIVE_SPEED_FULL = 1.0;
    public static final double DRIVE_SPEED_SLOW = 0.5;
    // What the wheels do in TeleOp when the sticks are released: FLOAT coasts, BRAKE holds.
    public static final DcMotor.ZeroPowerBehavior TELEOP_DRIVE_ZERO_POWER = DcMotor.ZeroPowerBehavior.FLOAT;

    // Odometry computer.
    public static final String PINPOINT = "pinpoint";

    // ===== 2. Shooters =====
    // These replace the old pol_shooter / nec_shooter names.
    public static final String SHOOTER_1 = "lower_shooter_motor";
    public static final String SHOOTER_2 = "upper_shooter_motor";

    // Starting direction assumptions carried over from the old shooter configuration.
    // Confirm motor direction on blocks before running the flywheels at speed.
    public static final DcMotorSimple.Direction SHOOTER_1_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction SHOOTER_2_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // Shooter encoder scaling: the existing code assumes 28 encoder ticks per
    // motor revolution. Verify this matches the actual shooter motor/encoder.
    public static final double SHOOTER_ENCODER_TICKS_PER_REV = 28.0;

    // Starting velocity setpoints retained from the previous season's code.
    // Both motors receive independent setpoints and independent PIDF gains.
    public static final double SHOOTER_1_RPM = 3500.0;
    public static final double SHOOTER_2_RPM = 4150.0;

    // RPM subtracted from both shooters for autonomous "runShooterSlower" shots.
    public static final double SHOOTER_AUTON_RPM_DROP = 20.0;

    // Starting PIDF values: shooter 1 values came from the previous code.
    // Shooter 2 starts with the same values and must be tuned independently.
    public static final double SHOOTER_1_P = 56.8;
    public static final double SHOOTER_1_I = 0.7;
    public static final double SHOOTER_1_D = 10.0;
    public static final double SHOOTER_1_F = 9.5;

    public static final double SHOOTER_2_P = 56.8;
    public static final double SHOOTER_2_I = 0.7;
    public static final double SHOOTER_2_D = 10.0;
    public static final double SHOOTER_2_F = 9.5;

    // ===== 3. Intake =====
    public static final String INTAKE = "intake";
    public static final DcMotorSimple.Direction IN_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final double INTAKE_POWER = 0.9;

    // ===== 4. Turret =====
    // The motor turns four times for one full turret revolution.
    // The controller measures turret angle from the encoder position at OpMode init.
    public static final String TURRET = "turret_rotator";
    public static final DcMotorSimple.Direction TURRET_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final double TURRET_GEAR_REDUCTION = 4.0;
    public static final double TURRET_MAX_ROTATION_DEGREES = 360.0;
    // goBILDA Yellow Jacket 312 RPM motor: 537.7 encoder ticks per gearbox
    // output-shaft revolution. The external 4:1 reduction means the turret
    // needs 537.7 * 4 = 2150.8 ticks for one full 360-degree revolution.
    public static final double TURRET_MOTOR_TICKS_PER_OUTPUT_REV = 537.7;
    // Keep jogging disabled until motor direction, startup reference, and
    // full mechanical travel have been verified with the robot safely supported.
    public static final boolean TURRET_MANUAL_CONTROL_ENABLED = false;
    public static final double TURRET_MANUAL_DEGREES_PER_SECOND = 120.0;
    // PID gains are in output-power per degree (P), per degree-second (I), and
    // per degree/second (D). These are conservative starting values, not tuned.
    public static final double TURRET_KP = 0.015;
    public static final double TURRET_KI = 0.0;
    public static final double TURRET_KD = 0.001;
    public static final double TURRET_KF = 0.0;
    public static final double TURRET_MAX_POWER = 0.30;
    public static final double TURRET_TOLERANCE_DEGREES = 0.5;

    // ===== 5. Hood =====
    // The servos face opposite directions; the right servo is reversed
    // in software so both receive the same logical hood position.
    public static final String HOOD_LEFT = "hood_l";
    public static final String HOOD_RIGHT = "hood_r";
    public static final boolean HOOD_RIGHT_REVERSED = true;
    public static final double HOOD_INITIAL_POSITION = 0.50;
    public static final double HOOD_MIN_POSITION = 0.10;
    public static final double HOOD_MAX_POSITION = 0.90;
    public static final double HOOD_ADJUST_STEP = 0.01;

    // ===== 6. Flower bar =====
    public static final String FLOWER_PLUNGER_LEFT = "flower_bar_l";
    public static final String FLOWER_PLUNGER_RIGHT = "flower_bar_r";

    // Servo positions, 0.0 to 1.0. The servos are mounted differently, so tune each side.
    public static final double FLOWER_LEFT_UP = 0.75;
    public static final double FLOWER_RIGHT_UP = 0.34;
    public static final double FLOWER_LEFT_DOWN = 0.0;
    public static final double FLOWER_RIGHT_DOWN = 0.76;

    // ===== 7. Driver controls =====
    public static final double TRIGGER_DEADBAND = 0.15;
    // Pose set at TeleOp init and when gamepad 1 X is pressed (inches, inches, radians).
    public static final double RESET_POSE_X = 0.0;
    public static final double RESET_POSE_Y = 0.0;
    public static final double RESET_POSE_HEADING = 0.0;

    // ===== 8. Autonomous timing (milliseconds) =====
    public static final int AUTO_INTAKE_REVERSE_MS = 100;

    public static final int TIPS_FIRST_SPINUP_MS = 1250;
    public static final int TIPS_FIRST_FEED_MS = 2000;
    public static final int TIPS_LATER_FEED_MS = 1750;
    public static final int TIPS_FLOWER_BAR_SETTLE_MS = 500;
    public static final int TIPS_FLOWER_PICKUP_MS = 2500;

    public static final int V2_FIRST_SPINUP_MS = 2000;
    public static final int V2_SECOND_SPINUP_MS = 4000;
    public static final int V2_FEED_MS = 3000;

    // ===== Legacy names: do not edit, change the values above =====
    // Backwards-compatible names used by older autonomous source files.
    @Deprecated public static final String SMALL_SHOOTER = SHOOTER_1;
    @Deprecated public static final String LARGE_SHOOTER = SHOOTER_2;
    @Deprecated public static final DcMotorSimple.Direction SMALL_SHOOTER_DIRECTION = SHOOTER_1_DIRECTION;
    @Deprecated public static final DcMotorSimple.Direction LARGE_SHOOTER_DIRECTION = SHOOTER_2_DIRECTION;
    @Deprecated public static final double SMALL_SHOOTER_RPM = SHOOTER_1_RPM;
    @Deprecated public static final double LARGE_SHOOTER_RPM = SHOOTER_2_RPM;

    // Retained only for older time-based autonomous helper code.
    @Deprecated public static final double SALS_X_CONSTANT = 6.7;
    @Deprecated public static final double SALS_Y_CONSTANT = 6.7;
    @Deprecated public static final double SALS_TURNING_CONSTANT = 6.7;
}
