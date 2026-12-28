package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.Config;

/** Single-motor pollen intake. */
public class Intake {
    private final LiveMotor motor;

    public Intake(HardwareMap map) {
        this(Hardware.find(map, DcMotor.class, Config.Names.INTAKE, Config.Names.OLD_INTAKE));
    }

    Intake(DcMotor intake) {
        motor = intake == null ? null : new LiveMotor(intake);
        if (intake == null) return;
        intake.setDirection(Config.Names.INTAKE_DIRECTION);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        stop();
    }

    public void in() {
        if (isAvailable()) motor.setPower(Config.Feed.INTAKE_POWER);
    }

    public void out() {
        if (isAvailable()) motor.setPower(-Config.Feed.OUTTAKE_POWER);
    }

    /** Not running. Call every loop; it is only sent when needed. */
    public void idle() {
        if (isAvailable()) motor.setPower(0.0);
    }

    /** Always sent, for the end of the OpMode. */
    public void stop() {
        if (isAvailable()) motor.stop();
    }

    public boolean isAvailable() { return motor != null; }
}
