package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;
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
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Disabled
@Autonomous(name = "Blue Pedro Path (Slow)", group = "Autonomous")
public class TestPedro extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(83.2087, 133.3977, 270);
    private final Pose point1 = poseFactory.of(119.4736, 94.1044, 0);
    private final Pose point2 = poseFactory.of(128.6165, 94.2424, 0.8648);
    private final Pose point3Start = poseFactory.of(128.6165, 94.2424, 0);
    private final Pose point3 = poseFactory.of(119.8529, 94.1409, 0);
    private final Pose point4Start = poseFactory.of(119.8529, 94.1409, 0);
    private final Pose point4 = poseFactory.of(80.7766, 7.2757, 90);
    private final Pose point4Control1 = poseFactory.of(128.0303, 29.7536, 0);
    private final Pose point4Control2 = poseFactory.of(74.063, 20.8847, 0);
    private final Pose point5Start = poseFactory.of(80.7766, 7.2757, 90);
    private final Pose point5 = poseFactory.of(94.978, 19.662, 270);
    private final Pose point5Control1 = poseFactory.of(80.3812, 33.9216, 0);
    private final Pose point6 = poseFactory.of(94.6283, 11.1994, -92.3663);
    private final Pose point7Start = poseFactory.of(94.6283, 11.1994, 270);
    private final Pose point7 = poseFactory.of(94.965, 21.5902, 270);
    private final Pose point8Start = poseFactory.of(94.965, 21.5902, 270);
    private final Pose point8 = poseFactory.of(80.5344, 7.001, 90);
    private final Pose point8Control1 = poseFactory.of(80.7082, 30.5695, 0);
    private final Pose point9Start = poseFactory.of(80.5344, 7.001, 90);
    private final Pose point9 = poseFactory.of(130.7638, 34.6219, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7()),
                follow(follower, path8()),
                follow(follower, path9())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        // Reduce autonomous speed while preserving the tuned Pedro follower.
        Constants.foresightConfig.maxAchievableForwardVelocity.set(40.0);
        Constants.foresightConfig.maxAchievableStrafeVelocity.set(36.0);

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

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).tangent();
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4Control2, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).tangent();
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.curve(point8Start, point8Control1, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }
}