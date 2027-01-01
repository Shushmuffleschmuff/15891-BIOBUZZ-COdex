
package org.firstinspires.ftc.teamcode.auton.Pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.config.Config;

@Autonomous(name = "TipsX2", group = "Autonomous")
public class TipsX2 extends PedroAuton {

    // ---------------------------------------------------------
    // AUTONOMOUS SHOT SETTINGS
    // ---------------------------------------------------------

    // Shot 1: Initial shot
    public static double SHOT_1_HOOD = 0.80;
    public static double SHOT_1_RPM = 3350;

    // Shot 2: First shooting position
    public static double SHOT_2_HOOD = 0.78;
    public static double SHOT_2_RPM = 3150;

    // Shot 3: After first flower pickup
    public static double SHOT_3_HOOD = 0.78;
    public static double SHOT_3_RPM = 3150;

    // Shot 4: Second shooting position
    public static double SHOT_4_HOOD = 0.78;
    public static double SHOT_4_RPM = 3150;

    // ---------------------------------------------------------
    // TUNING
    // ---------------------------------------------------------

    private static final double HIVE_SHOT_ANGLE_1 = -125.0;
    private static final double HIVE_SHOT_ANGLE_2 = 190.0;
    private static final double HIVE_SHOT_ANGLE_3 = 210.0;

    private static final double FLOWER_BAR_WAIT = 0.75;
    private static final double FLOWER_INTAKE_WAIT = 1.5;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---------------------------------------------------------
    // POSES
    // ---------------------------------------------------------

    private final Pose tipsX2 =
            poseFactory.of(32, 9.7162, 180);

    private final Pose prepareToShoot1 =
            poseFactory.of(8.8019, 9.2141, 180);

    private final Pose setupShotStart =
            poseFactory.of(8.8019, 9.2141, 180);

    private final Pose setupShot =
            poseFactory.of(26.721, 17.7768, 180);

    private final Pose moveToShoot =
            poseFactory.of(47.9821, 121.2187, 90);

    private final Pose moveToShootControl1 =
            poseFactory.of(25.7129, 109.688, 0);

    private final Pose pickUpFlower =
            poseFactory.of(48.0537, 131, 90);

    private final Pose goAwayFromFlower =
            poseFactory.of(48.2131, 117.3998, 90.7338);

    private final Pose goToFlowerStart =
            poseFactory.of(48.2131, 117.3998, 90);

    private final Pose goToFlower =
            poseFactory.of(20.183, 46.96, 180);

    private final Pose goToFlowerControl1 =
            poseFactory.of(17.2145, 100.2614, 0);

    private final Pose pickUpFlower2 =
            poseFactory.of(11.4534, 46.8715, 180);

    private final Pose goAwayFromFlower2 =
            poseFactory.of(21.1049, 46.913, -179.7252);

    private final Pose moveToShoot2Start =
            poseFactory.of(21.1049, 46.913, 180);

    private final Pose moveToShoot2 =
            poseFactory.of(36.0458, 123.7384, 90);

    private final Pose moveToShoot2Control1 =
            poseFactory.of(19.4212, 119.1685, 0);

    private final Pose parkStart =
            poseFactory.of(36.0458, 123.7384, 90);

    private final Pose park =
            poseFactory.of(10.7787, 95.652, 0);

    private final Pose parkControl1 =
            poseFactory.of(38.3881, 94.7776, 0);

    // ---------------------------------------------------------
    // START POSE
    // ---------------------------------------------------------

    @Override
    protected Pose startPose() {
        return tipsX2;
    }

    // ---------------------------------------------------------
    // WAIT COMMAND
    // ---------------------------------------------------------

    private Command waitCommand(double seconds) {

        double[] startTime = {0};

        return new CommandBuilder()
                .setStart(() -> {
                    startTime[0] = System.nanoTime();
                })
                .setExecute(() -> {
                    // Intentionally empty.
                })
                .setDone(() ->
                        (System.nanoTime() - startTime[0])
                                / 1_000_000_000.0 >= seconds
                );
    }

    // ---------------------------------------------------------
    // SET INDIVIDUAL SHOT SETTINGS
    // ---------------------------------------------------------

    private Command setShotSettings(
            double hoodPosition,
            double rpm
    ) {

        return new CommandBuilder()
                .setStart(() -> {

                    hoodTo(hoodPosition);

                    Config.Flywheel.LOWER_RPM = rpm;
                    Config.Flywheel.UPPER_RPM = rpm;

                })
                .setExecute(() -> {
                    // Intentionally empty.
                })
                .setDone(() -> true);
    }

    // ---------------------------------------------------------
    // AUTONOMOUS ROUTINE
    // ---------------------------------------------------------

    @Override
    public Command autoRoutine() {

        return sequential(

                // =============================================
                // SHOT 1: INITIAL SHOT
                // =============================================

                turretAimAtAngle(HIVE_SHOT_ANGLE_1, 0),

                setShotSettings(
                        SHOT_1_HOOD,
                        SHOT_1_RPM
                ),

                flywheelsOn(),
                intakeIn(),

                waitCommand(1),
                shoot(),

                // =============================================
                // ORIGINAL DRIVING SEQUENCE
                // =============================================

                flywheelsOn(),
                intakeIn(),

                turretAimAtAngle(HIVE_SHOT_ANGLE_2, 0),

                follow(follower, prepareToShoot1()),
                follow(follower, setupShot()),
                follow(follower, moveToShoot()),

                // =============================================
                // SHOT 2: FIRST SHOOTING POSITION
                // =============================================

                setShotSettings(
                        SHOT_2_HOOD,
                        SHOT_2_RPM
                ),

                shoot(),

                // =============================================
                // FIRST FLOWER PICKUP
                // =============================================

                waitCommand(FLOWER_BAR_WAIT),
                flowerBarDown(),
                waitCommand(FLOWER_BAR_WAIT),

                intakeIn(),

                follow(follower, pickUpFlower()),

                waitCommand(FLOWER_INTAKE_WAIT),

                // =============================================
                // SHOT 3: AFTER FIRST FLOWER PICKUP
                // =============================================

                setShotSettings(
                        SHOT_3_HOOD,
                        SHOT_3_RPM
                ),

                shoot(),

                follow(follower, goAwayFromFlower()),

                waitCommand(FLOWER_BAR_WAIT),
                flowerBarUp(),
                waitCommand(FLOWER_BAR_WAIT),

                intakeStop(),

                // =============================================
                // SECOND FLOWER PICKUP
                // =============================================

                follow(follower, goToFlower()),

                waitCommand(FLOWER_BAR_WAIT),
                flowerBarDown(),
                waitCommand(FLOWER_BAR_WAIT),

                intakeIn(),

                follow(follower, pickUpFlower2()),

                waitCommand(FLOWER_INTAKE_WAIT),

                follow(follower, goAwayFromFlower2()),

                waitCommand(FLOWER_BAR_WAIT),
                flowerBarUp(),
                waitCommand(FLOWER_BAR_WAIT),

                intakeStop(),

                // =============================================
                // SECOND SHOOTING POSITION
                // =============================================

                turretAimAtAngle(HIVE_SHOT_ANGLE_3, 0),

                follow(follower, moveToShoot2()),

                // =============================================
                // SHOT 4
                // =============================================

                setShotSettings(
                        SHOT_4_HOOD,
                        SHOT_4_RPM
                ),

                shoot(),

                // =============================================
                // FINISH
                // =============================================

                intakeStop(),
                flywheelsOff(),
                turretAimAtAngle(0, 0),

                follow(follower, park())
        );
    }

    // ---------------------------------------------------------
    // PATHS
    // ---------------------------------------------------------

    public Path prepareToShoot1() {

        return Paths.line(
                tipsX2,
                prepareToShoot1
        ).linear(
                tipsX2,
                prepareToShoot1
        );
    }

    public Path setupShot() {

        return Paths.line(
                setupShotStart,
                setupShot
        ).linear(
                setupShotStart,
                setupShot
        );
    }

    public Path moveToShoot() {

        return Paths.curve(
                setupShot,
                moveToShootControl1,
                moveToShoot
        ).constant(moveToShoot);
    }

    public Path pickUpFlower() {

        return Paths.line(
                moveToShoot,
                pickUpFlower
        ).constant(pickUpFlower);
    }

    public Path goAwayFromFlower() {

        return Paths.line(
                pickUpFlower,
                goAwayFromFlower
        ).reverseTangent();
    }

    public Path goToFlower() {

        return Paths.curve(
                goToFlowerStart,
                goToFlowerControl1,
                goToFlower
        ).linear(
                goToFlowerStart,
                goToFlower
        );
    }

    public Path pickUpFlower2() {

        return Paths.line(
                goToFlower,
                pickUpFlower2
        ).constant(pickUpFlower2);
    }

    public Path goAwayFromFlower2() {

        return Paths.line(
                pickUpFlower2,
                goAwayFromFlower2
        ).reverseTangent();
    }

    public Path moveToShoot2() {

        return Paths.curve(
                moveToShoot2Start,
                moveToShoot2Control1,
                moveToShoot2
        ).linear(
                moveToShoot2Start,
                moveToShoot2
        );
    }

    public Path park() {

        return Paths.curve(
                parkStart,
                parkControl1,
                park
        ).linear(
                parkStart,
                park
        );
    }
}
