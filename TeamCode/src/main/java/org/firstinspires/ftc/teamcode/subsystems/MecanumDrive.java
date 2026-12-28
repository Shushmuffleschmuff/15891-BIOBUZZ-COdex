package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.Config;

/** Four-motor mecanum drive. Stick values go straight to the motors: no ramp, no curve. */
public class MecanumDrive {
    /** Front left, front right, back left, back right. Null if any motor is missing. */
    private final LiveMotor[] wheels;

    public MecanumDrive(HardwareMap map) {
        this(Hardware.find(map, DcMotor.class, Config.Names.FRONT_LEFT),
                Hardware.find(map, DcMotor.class, Config.Names.FRONT_RIGHT),
                Hardware.find(map, DcMotor.class, Config.Names.BACK_LEFT),
                Hardware.find(map, DcMotor.class, Config.Names.BACK_RIGHT));
    }

    MecanumDrive(DcMotor fl, DcMotor fr, DcMotor bl, DcMotor br) {
        if (fl == null || fr == null || bl == null || br == null) {
            wheels = null;
            return;
        }
        wheels = new LiveMotor[] {
                wheel(fl, Config.Names.FRONT_LEFT_DIRECTION),
                wheel(fr, Config.Names.FRONT_RIGHT_DIRECTION),
                wheel(bl, Config.Names.BACK_LEFT_DIRECTION),
                wheel(br, Config.Names.BACK_RIGHT_DIRECTION)};
        stop();
    }

    private static LiveMotor wheel(DcMotor motor, DcMotorSimple.Direction direction) {
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(Config.Drive.BRAKE_IN_TELEOP
                ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return new LiveMotor(motor);
    }

    /** Strafe right, forward, and turn clockwise are positive. All inputs -1 to 1. */
    public void drive(double strafe, double forward, double turn) {
        if (!isAvailable()) return;
        double[] powers = MecanumMath.mix(strafe, forward, turn);
        for (int i = 0; i < wheels.length; i++) wheels[i].setPower(powers[i]);
    }

    /** Always sent to the motors. */
    public void stop() {
        if (!isAvailable()) return;
        for (LiveMotor wheel : wheels) wheel.stop();
    }

    /** False if any drive motor is missing. The drive then does nothing. */
    public boolean isAvailable() { return wheels != null; }
}
