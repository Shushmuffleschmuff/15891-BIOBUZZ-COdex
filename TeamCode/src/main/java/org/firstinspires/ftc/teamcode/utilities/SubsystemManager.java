package org.firstinspires.ftc.teamcode.utilities;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.FlowerPlunger;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooters;
import org.firstinspires.ftc.teamcode.subsystems.SimpleMecanumDrive;

/** Shared hardware subsystem initialization for TeleOp and autonomous OpModes. */
public class SubsystemManager {
    public final SimpleMecanumDrive drive;
    public final Shooters shooters;
    public final Intake intake;
    public final FlowerPlunger flowerPlunger;

    public SubsystemManager(HardwareMap hmap, Telemetry telemetry) {
        drive = new SimpleMecanumDrive(hmap, telemetry);
        shooters = new Shooters(hmap);
        intake = new Intake(hmap, telemetry);
        flowerPlunger = new FlowerPlunger(hmap);
    }
}
