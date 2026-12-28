package org.firstinspires.ftc.teamcode.auton.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auton.PedroAuton;
import org.firstinspires.ftc.teamcode.config.Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "TipsX2", group = "Autonomous")
public class TipsX2 extends PedroAuton {
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(61.792, 8.6977, 90);
    private final Pose prepareToShoot1 = poseFactory.of(56, 13, 90);
    private final Pose goToPositionIntake1 = poseFactory.of(28.3862, 9.2539, 180);
    private final Pose goIntake1 = poseFactory.of(9.2902, 9.0169, 180);
    private final Pose goLineUpForSideSwitchStart = poseFactory.of(9.2902, 9.0169, 180);
    private final Pose goLineUpForSideSwitch = poseFactory.of(29.6979, 27.577, -90);
    private final Pose goToShootStart = poseFactory.of(29.6979, 27.577, -55);
    private final Pose goToShoot = poseFactory.of(30.5957, 123.551, -90);
    private final Pose turnToFlowerStart = poseFactory.of(30.5957, 123.551, -55);
    private final Pose turnToFlower = poseFactory.of(46.9221, 107.9514, 90);
    private final Pose turnToFlowerControl1 = poseFactory.of(36.475, 105.2568, 0);
    private final Pose pickupFromFlower = poseFactory.of(46.8731, 129.4161, 90);
    private final Pose point8 = poseFactory.of(47.0556, 108.0446, 90.4895);
    private final Pose point9Start = poseFactory.of(47.0556, 108.0446, 90);
    private final Pose point9 = poseFactory.of(30.835, 122.9634, -54);
    private final Pose point9Control1 = poseFactory.of(36.726, 104.8674, 0);
    private final Pose point10Start = poseFactory.of(30.835, 122.9634, -54);
    private final Pose point10 = poseFactory.of(11.9599, 123.5833, 0);
    private final Pose point10Control1 = poseFactory.of(17.4746, 127.2746, 0);

    // Autonomous routine: single intake + paired shooters + flower plunger.
    public Command autoRoutine() {
        return sequential(
                runShooter,
                waitMs(Config.TIPS_FIRST_SPINUP_MS),
                runIntake,
                waitMs(Config.TIPS_FIRST_FEED_MS),
                stopShooter,
                stopIntake,
                runIntake,

                follow(follower, prepareToShoot1()),
                follow(follower, goToPositionIntake1()),
                follow(follower, goIntake1()),
                follow(follower, goLineUpForSideSwitch()),
                stopIntake,
                flowerBarDown,

                revIntake,
                waitMs(Config.AUTO_INTAKE_REVERSE_MS),
                stopIntake,
                runShooterSlower,
                follow(follower, goToShoot()),
                flowerBarUp,
                runIntake,
                waitMs(Config.TIPS_LATER_FEED_MS),
                stopShooter,
                stopIntake,

                follow(follower, turnToFlower()),
                runIntake,
                flowerBarDown,
                waitMs(Config.TIPS_FLOWER_BAR_SETTLE_MS),
                follow(follower, pickupFromFlower()),
                waitMs(Config.TIPS_FLOWER_PICKUP_MS),
                follow(follower, path8()),
                stopIntake,
                revIntake,
                waitMs(Config.AUTO_INTAKE_REVERSE_MS),
                stopIntake,
                runShooterSlower,
                follow(follower, path9()),
                runIntake,
                waitMs(Config.TIPS_LATER_FEED_MS),
                stopShooter,
                stopIntake,
                flowerBarUp,
                follow(follower, path10())
        );
    }

    @Override
    public void runOpMode() {
        super.runOpMode();
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            telemetry.update();
        }
    }

    public Path prepareToShoot1() {
        return Paths.line(start, prepareToShoot1).constant(prepareToShoot1);
    }
    public Path goToPositionIntake1() {
        return Paths.line(prepareToShoot1, goToPositionIntake1).constant(goToPositionIntake1);
    }
    public Path goIntake1() {
        return Paths.line(goToPositionIntake1, goIntake1).constant(goIntake1);
    }
    public Path goLineUpForSideSwitch() {
        return Paths.line(goLineUpForSideSwitchStart, goLineUpForSideSwitch)
                .linear(goLineUpForSideSwitchStart, goLineUpForSideSwitch);
    }
    public Path goToShoot() {
        return Paths.line(goToShootStart, goToShoot).linear(goToShootStart, goToShoot);
    }
    public Path turnToFlower() {
        return Paths.curve(turnToFlowerStart, turnToFlowerControl1, turnToFlower)
                .linear(turnToFlowerStart, turnToFlower);
    }
    public Path pickupFromFlower() {
        return Paths.line(turnToFlower, pickupFromFlower).constant(pickupFromFlower);
    }
    public Path path8() {
        return Paths.line(pickupFromFlower, point8).reverseTangent();
    }
    public Path path9() {
        return Paths.curve(point9Start, point9Control1, point9).linear(point9Start, point9);
    }
    public Path path10() {
        return Paths.curve(point10Start, point10Control1, point10).linear(point10Start, point10);
    }
}
