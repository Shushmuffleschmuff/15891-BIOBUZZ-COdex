package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.Config;

/** Single-motor pollen intake. Telemetry is intentionally kept in the OpMode. */
public class Intake {
    private final DcMotor intake;

    public Intake(HardwareMap hmap, Telemetry ignoredTelemetry) {
        intake = hmap.get(DcMotor.class, Config.INTAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setDirection(Config.IN_DIRECTION);
        intake.setPower(0.0);
    }

    public void intakeRun() { intake.setPower(Config.INTAKE_POWER); }
    public void intakeStop() { intake.setPower(0.0); }
    public void intakeReversed() { intake.setPower(-Config.INTAKE_POWER); }
}
