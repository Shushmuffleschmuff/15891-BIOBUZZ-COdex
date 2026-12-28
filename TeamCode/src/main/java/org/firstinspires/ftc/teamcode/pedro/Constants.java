package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.Config;

/**
 * PedroPathing v3 setup. NOTHING HERE IS TUNED YET: the old numbers were erased on purpose.
 * The tuning steps are in whereIsIt.md.
 *
 * Keep the imports that look unused (Controller, Matrix, Vector2D). The code the Foresight Tuner
 * prints needs them.
 */
public class Constants {

    /** Set to true after pasting the Pinpoint Tuner's result into localizerConfig below. */
    public static boolean PINPOINT_TUNED = false;

    /** Motor names and directions come from Config.Names. Change them there, not here. */
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(Config.Names.FRONT_LEFT);
        c.frontRightName.set(Config.Names.FRONT_RIGHT);
        c.backLeftName.set(Config.Names.BACK_LEFT);
        c.backRightName.set(Config.Names.BACK_RIGHT);
        c.frontLeftDirection.set(Config.Names.FRONT_LEFT_DIRECTION);
        c.frontRightDirection.set(Config.Names.FRONT_RIGHT_DIRECTION);
        c.backLeftDirection.set(Config.Names.BACK_LEFT_DIRECTION);
        c.backRightDirection.set(Config.Names.BACK_RIGHT_DIRECTION);
    });

    // ===== UNTUNED: replace this whole block with the code the Pinpoint Tuner prints =====
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set(Config.Names.PINPOINT);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.0); // UNTUNED
        c.yPodOffset.set(0.0); // UNTUNED
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD); // UNTUNED
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD); // UNTUNED
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    // ===== end of Pinpoint block =====

    // ===== UNTUNED: replace this line with the code the Foresight Tuner prints =====
    public static ForesightConfig foresightConfig = null;
    // ===== end of Foresight block =====

    /** Where the robot is. Works before tuning, but the position drifts when the robot turns. */
    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    /**
     * Sends the Pinpoint its settings again. It forgets them when it loses power, and Pedro only
     * sends them when the localizer is created. Keeps the position and does not wait.
     */
    public static void sendPinpointSettings(GoBildaPinpointDriver pinpoint) {
        PinpointConfig c = localizerConfig;
        pinpoint.setOffsets(c.xPodOffset.get(), c.yPodOffset.get(), c.offsetUnits.get());
        if (c.ticksPerUnit.get().isPresent()) {
            pinpoint.setEncoderResolution(c.ticksPerUnit.get().getAsDouble(), c.encoderResolutionUnit.get());
        } else {
            pinpoint.setEncoderResolution(c.podType.get());
        }
        pinpoint.setEncoderDirections(c.xPodDirection.get(), c.yPodDirection.get());
    }

    public static Drivetrain createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    /** The path-following maths. Stops with a clear message until the Foresight Tuner has been run. */
    public static Foresight createForesight() {
        if (foresightConfig == null) {
            throw new IllegalStateException("Foresight is not tuned. Run the Foresight Tuner and paste "
                    + "its code over foresightConfig in pedro/Constants.java.");
        }
        return new Foresight(foresightConfig);
    }

    /** Follows paths, for autonomous. Needs all the tuning done first. */
    public static Follower createFollower(HardwareMap hardwareMap) {
        Foresight foresight = createForesight(); // first, so an untuned robot stops before using hardware
        return new Follower(createLocalizer(hardwareMap), createDrivetrain(hardwareMap), foresight);
    }
}
