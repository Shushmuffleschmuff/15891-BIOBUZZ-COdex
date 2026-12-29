package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.api.Paths.*;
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
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "TipsX2", group = "Autonomous")
public class TipsX2 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose tipsX2 = poseFactory.of(32, 9.7162, 90);
    private final Pose prepareToShoot1 = poseFactory.of(8.8019, 9.2141, 180);
    private final Pose setupShotStart = poseFactory.of(8.8019, 9.2141, 180);
    private final Pose setupShot = poseFactory.of(26.721, 17.7768, 180);
    private final Pose moveToShoot = poseFactory.of(47.1024, 121.2207, 90);
    private final Pose moveToShootControl1 = poseFactory.of(25.7129, 109.688, 0);
    private final Pose pickUpFlower = poseFactory.of(47.0977, 130.9091, 90);
    private final Pose goAwayFromFlower = poseFactory.of(47.0153, 117.2805, 89.6538);
    private final Pose goToFlowerStart = poseFactory.of(47.0153, 117.2805, 90);
    private final Pose goToFlower = poseFactory.of(17.6413, 46.8978, 180);
    private final Pose goToFlowerControl1 = poseFactory.of(14.4057, 99.8702, 0);
    private final Pose pickUpFlower2 = poseFactory.of(9.4009, 46.8715, 180);
    private final Pose goAwayFromFlower2 = poseFactory.of(21.1049, 46.913, -179.7969);
    private final Pose moveToShoot2Start = poseFactory.of(21.1049, 46.913, 180);
    private final Pose moveToShoot2 = poseFactory.of(39.4444, 123.8277, 90);
    private final Pose moveToShoot2Control1 = poseFactory.of(21.7515, 117.722, 0);
    private final Pose parkStart = poseFactory.of(39.4444, 123.8277, 90);
    private final Pose park = poseFactory.of(10.7787, 95.652, 0);
    private final Pose parkControl1 = poseFactory.of(42.1358, 95.4658, 0);


    // Autonomous routine
    public Command autoRoutine() {
//start shooting pollen
        return sequential(
                //start turret and shoot
                //start intaking
                follow(follower, prepareToShoot1()),
                follow(follower, setupShot()),
                follow(follower, moveToShoot()),
                //shoot
                //bring flower bar down
                //start intaking
                follow(follower, pickUpFlower()),
                //shoot
                follow(follower, goAwayFromFlower()),
                //bring flower bar up
                //stop intaking
                follow(follower, goToFlower()),
                //flower bar down
                //start intaking
                follow(follower, pickUpFlower2()),
                follow(follower, goAwayFromFlower2()),
                //flower bar up
                follow(follower, moveToShoot2()),
                //shoot
                follow(follower, park())

        );
    }

    @Override
    public void runOpMode() {
        runOpMode();
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(prepareToShoot1);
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
        return Paths.line(tipsX2, prepareToShoot1).constant(prepareToShoot1);
    }

    public Path setupShot() {
        return Paths.line(setupShotStart, setupShot).linear(setupShotStart, setupShot);
    }

    public Path moveToShoot() {
        return Paths.curve(setupShot, moveToShootControl1, moveToShoot).constant(moveToShoot);
    }

    public Path pickUpFlower() {
        return Paths.line(moveToShoot, pickUpFlower).constant(pickUpFlower);
    }

    public Path goAwayFromFlower() {
        return Paths.line(pickUpFlower, goAwayFromFlower).reverseTangent();
    }

    public Path goToFlower() {
        return Paths.curve(goToFlowerStart, goToFlowerControl1, goToFlower).linear(goToFlowerStart, goToFlower);
    }

    public Path pickUpFlower2() {
        return Paths.line(goToFlower, pickUpFlower2).constant(pickUpFlower2);
    }

    public Path goAwayFromFlower2() {
        return Paths.line(pickUpFlower2, goAwayFromFlower2).reverseTangent();
    }

    public Path moveToShoot2() {
        return Paths.curve(moveToShoot2Start, moveToShoot2Control1, moveToShoot2).linear(moveToShoot2Start, moveToShoot2);
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }
}

