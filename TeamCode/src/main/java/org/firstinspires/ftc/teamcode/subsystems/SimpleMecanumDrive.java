package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.Config;

/** Four-motor mecanum drive with normalized wheel powers. */
public class SimpleMecanumDrive {
    private final DcMotor fl;
    private final DcMotor fr;
    private final DcMotor bl;
    private final DcMotor br;

    public SimpleMecanumDrive(HardwareMap hmap, org.firstinspires.ftc.robotcore.external.Telemetry ignoredTelemetry) {
        fl = hmap.get(DcMotor.class, Config.FRONT_LEFT);
        fr = hmap.get(DcMotor.class, Config.FRONT_RIGHT);
        bl = hmap.get(DcMotor.class, Config.BACK_LEFT);
        br = hmap.get(DcMotor.class, Config.BACK_RIGHT);

        fl.setDirection(Config.FL_DIRECTION);
        fr.setDirection(Config.FR_DIRECTION);
        bl.setDirection(Config.BL_DIRECTION);
        br.setDirection(Config.BR_DIRECTION);

        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        fl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stop();
    }

    /** x = strafe right, y = forward, turn = rotate clockwise; all inputs -1..1. */
    public void move(double x, double y, double turn) {
        double flPower = y + x + turn;
        double frPower = y - x - turn;
        double blPower = y - x + turn;
        double brPower = y + x - turn;

        double max = Math.max(1.0, Math.max(
                Math.max(Math.abs(flPower), Math.abs(frPower)),
                Math.max(Math.abs(blPower), Math.abs(brPower))));

        fl.setPower(flPower / max);
        fr.setPower(frPower / max);
        bl.setPower(blPower / max);
        br.setPower(brPower / max);
    }

    public void stop() { move(0.0, 0.0, 0.0); }

    /** BRAKE holds the wheels at zero power; FLOAT lets the robot coast. */
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        fl.setZeroPowerBehavior(behavior);
        fr.setZeroPowerBehavior(behavior);
        bl.setZeroPowerBehavior(behavior);
        br.setZeroPowerBehavior(behavior);
    }
}
