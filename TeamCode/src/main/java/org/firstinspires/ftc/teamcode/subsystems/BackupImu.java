package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.config.Config;

/**
 * The IMU inside the REV hub, used only when the Pinpoint is lost. Each reading takes time, so
 * TeleOp does not read it during normal aiming.
 */
public final class BackupImu {
    private final IMU imu;

    /** Only call this in init: setting the IMU up is slow. */
    public BackupImu(HardwareMap map) {
        IMU found = Hardware.find(map, IMU.class, Config.Names.IMU);
        boolean ready = found != null && found.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(Config.Names.HUB_LOGO, Config.Names.HUB_USB)));
        imu = ready ? found : null;
    }

    public boolean isAvailable() { return imu != null; }

    /** Degrees, counter-clockwise positive. NaN if it could not be read. */
    public double headingDeg() {
        if (imu == null) return Double.NaN;
        YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
        // A failed read comes back as zeros with no time on it.
        return angles.getAcquisitionTime() == 0 ? Double.NaN : angles.getYaw(AngleUnit.DEGREES);
    }
}
