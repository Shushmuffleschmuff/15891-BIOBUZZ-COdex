package org.firstinspires.ftc.teamcode.config;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.Sorter;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;


/**
 * The one place to change robot settings. Every OpMode reads these values.
 *
 * Contents:
 *   Names        hardware names and motor directions (rebuild to change)
 *   Field        reset corner and robot size (rebuild to change)
 *   Drive        driver speeds and coast/brake (rebuild to change)
 *   Flywheel     target RPM and PIDF                         [live in Panels]
 *   Turret       aim PID, limits, aim offset                 [live in Panels]
 *   Servos       hood, gate and flower bar positions         [live in Panels]
 *   Feed         intake power and shooting timing            [live in Panels]
 *
 * Live values apply as soon as they are entered in Panels and go back to the numbers below when
 * the robot restarts. Copy the good ones here to keep them.
 *
 * Pedro and Pinpoint tuning results go in pedro/Constants.java.
 */
public final class Config {
    private Config() { }

    /** Names must match the Driver Station configuration. OLD_ names are tried second. */
    public static final class Names {
        private Names() { }

        public static final String FRONT_LEFT = "fl";
        public static final String FRONT_RIGHT = "fr";
        public static final String BACK_LEFT = "bl";
        public static final String BACK_RIGHT = "br";
        public static final Direction FRONT_LEFT_DIRECTION = Direction.REVERSE;
        public static final Direction FRONT_RIGHT_DIRECTION = Direction.FORWARD;
        public static final Direction BACK_LEFT_DIRECTION = Direction.REVERSE;
        public static final Direction BACK_RIGHT_DIRECTION = Direction.FORWARD;

        public static final String LOWER_SHOOTER = "lower_shooter_motor";
        public static final String OLD_LOWER_SHOOTER = "pol_shooter";
        public static final Direction LOWER_SHOOTER_DIRECTION = Direction.FORWARD;
        public static final String UPPER_SHOOTER = "upper_shooter_motor";
        public static final String OLD_UPPER_SHOOTER = "nec_shooter";
        public static final Direction UPPER_SHOOTER_DIRECTION = Direction.REVERSE;

        public static final String INTAKE = "intake";
        public static final String OLD_INTAKE = "in";
        public static final Direction INTAKE_DIRECTION = Direction.REVERSE;

        public static final String TURRET = "turret_rotator";
        /** Must make a positive angle turn the turret counter-clockwise seen from above. */
        public static final Direction TURRET_DIRECTION = Direction.FORWARD;

        public static final String GATE = "gate";
        /** The old sorter servo. If it is still configured it is parked out of the pollen's way. */
        public static final String SORTER = "sort";
        public static final String HOOD_LEFT = "hood_l";
        public static final String HOOD_RIGHT = "hood_r";
        public static final boolean HOOD_RIGHT_REVERSED = true;
        public static final String FLOWER_BAR = "flower_bar_r";
        public static final String PINPOINT = "pinpoint";

        /** Backup heading for when the Pinpoint is lost: the IMU inside a REV hub. */
        public static final String IMU = "imu";
        /** CHECK: how that hub is mounted. Turning the robot left must raise the IMU heading. */
        public static final LogoFacingDirection HUB_LOGO = LogoFacingDirection.UP;
        public static final UsbFacingDirection HUB_USB = UsbFacingDirection.FORWARD;
    }

    /**
     * Field frame, the same as team 33950: inches, origin at the field centre, +X toward the BLUE
     * side, +Y away from the audience, heading radians counter-clockwise from +X.
     */
    public static final class Field {
        private Field() { }

        /** Inside face of the walls (FIRST CAD, as used by 33950). */
        public static final double WALL_IN = 70.674;
        /** Drive centre to the robot's back, inches. MEASURE: this is 33950's robot. */
        public static final double ROBOT_CENTRE_TO_BACK_IN = 7.8;
        /** Robot width, inches. MEASURE: this is 33950's robot. */
        public static final double ROBOT_WIDTH_IN = 17.84;
        /** How long X must be held to reset, seconds. */
        public static final double RESET_HOLD_S = 0.5;
        /** Backup aiming only: keep holding X this long in the corner to go back to the Pinpoint. */
        public static final double PINPOINT_RETURN_HOLD_S = 2.0;
    }

    public static final class Drive {
        private Drive() { }

        public static final double FULL_SPEED = 1.0;
        /** D-pad up switches between full and slow. TeleOp always starts at full. */
        public static final double SLOW_SPEED = 0.5;
        /** false = coast when the sticks are released. */
        public static final boolean BRAKE_IN_TELEOP = false;
        /** Robot top speed, in/s. Used only to reject impossible Pinpoint readings. */
        public static final double MAX_SPEED_IN_PER_S = 60.0;
        public static final double TRIGGER_DEADBAND = 0.15;
    }

    // @Pinned: without it Sloth gives the robot code its own copy, and Panels changes do nothing.

    public static final class Flywheel {
        private Flywheel() { }

        /** Both motors turn one flywheel. Its speed comes from the lower motor's encoder. */
        @Sorter(sort = 1) public static double LOWER_RPM = 3350.0;
        @Sorter(sort = 2) public static double LOWER_P = 131.91;
        @Sorter(sort = 3) public static double LOWER_I = 0.0;
        @Sorter(sort = 4) public static double LOWER_D = 0.0;
        /** Power that holds the speed. Flywheel Auto Tune measures it. Same units as the REV hub. */
        @Sorter(sort = 5) public static double LOWER_F = 14.38;

        /** NOT USED: the upper motor turns the same flywheel. The same goes for the four below. */
        @Sorter(sort = 6) public static double UPPER_RPM = 3350.0;
        @Sorter(sort = 7) public static double UPPER_P = 131.91;
        @Sorter(sort = 8) public static double UPPER_I = 0.0;
        @Sorter(sort = 9) public static double UPPER_D = 0.0;
        @Sorter(sort = 10) public static double UPPER_F = 14.38;

        /** D-pad right / left changes both targets by this much. */
        public static final double RPM_STEP = 50.0;
        /** Within this many RPM of target counts as up to speed. */
        @Sorter(sort = 11) public static double READY_WITHIN_RPM = 150.0;

        /** Bang-bang: this far below target, or more, the motor gets full power. 0 turns it off. */
        @Sorter(sort = 12) public static double FULL_POWER_BELOW_RPM = 300.0;
        /** Full power ends this far below target and the PIDF takes over. Raise it if it overshoots. */
        @Sorter(sort = 13) public static double FULL_POWER_ENDS_RPM = 100.0;

        public static final double TICKS_PER_REV = 28.0;
    }

    public static final class Turret {
        private Turret() { }

        /** Power per degree, per degree-second, per degree/second. */
        @Sorter(sort = 1) public static double P = 0.015;
        @Sorter(sort = 2) public static double I = 0.35;
        @Sorter(sort = 3) public static double D = 0.003;

        /** Power per degree/second the target angle is moving, so the turret keeps up while the robot
         *  turns. Starts at 1 / (312 RPM / 4 * 6), the turret's free speed at full power. */
        @Sorter(sort = 4) public static double TURN_FEEDFORWARD = 0.0021;

        /** Lower this first if the turret swings too hard. If it wobbles, lower P. */
        @Sorter(sort = 5) public static double MAX_POWER = 0.80;

        /** Added to every aim, degrees, positive counter-clockwise. Use it if shots land to one side. */
        @Sorter(sort = 6) public static double AIM_OFFSET_DEG = 0.0;

        /** Forward/backward distance from the robot's localization center to the turret pivot, inches.
         *  Positive = forward, negative = backward. Used by the aiming geometry. */
        @Sorter(sort = 7) public static double TURRET_FORWARD_OFFSET_INCHES = 2.0;

        /** Travel either side of straight ahead. CHECK against the real wiring before widening. */
        @Sorter(sort = 8) public static double MIN_DEG = -180.0;
        @Sorter(sort = 9) public static double MAX_DEG = 180.0;

        /** Gamepad 2's bumpers move the aim this much per press. */
        @Sorter(sort = 10) public static double NUDGE_DEG = 2.0;

        public static final double TOLERANCE_DEG = 0.25;
        public static final double ON_TARGET_DEG = 2.0;
        /** 537.7 ticks per motor output turn, geared 4:1 to the turret. */
        public static final double TICKS_PER_DEGREE = 537.7 * 4.0 / 360.0;
    }

    /** All positions 0.0 to 1.0. */
    public static final class Servos {
        private Servos() { }

        @Sorter(sort = 1) public static double HOOD = 0.80;
        @Sorter(sort = 2) public static double GATE_OPEN = 0.70;
        @Sorter(sort = 3) public static double GATE_CLOSED = 0.25;
        @Sorter(sort = 4) public static double FLOWER_UP = 0.6;
        @Sorter(sort = 5) public static double FLOWER_DOWN = 0.0;

        public static final double HOOD_MIN = 0.6;
        public static final double HOOD_MAX = 1.0;
        public static final double SORTER_PARKED = 0.675;
    }

    public static final class Feed {
        private Feed() { }

        @Sorter(sort = 1) public static double INTAKE_POWER = 0.9;
        @Sorter(sort = 2) public static double OUTTAKE_POWER = 0.9;
        /** Holding shoot feeds anyway after this long, even if the flywheels are not at speed. */
        @Sorter(sort = 3) public static double MAX_SPINUP_WAIT_S = 2.0;
        /** Time for the gate to swing open before pollen is fed. */
        @Sorter(sort = 4) public static double GATE_OPEN_S = 0.2;
        /** How long gamepad 2's Y feeds before closing the gate. */
        @Sorter(sort = 5) public static double AUTO_SHOT_S = 1.0;
    }
}