package org.firstinspires.ftc.teamcode.auto;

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

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "ThreeTipAuto", group = "Autonomous")
public class ThreeTipAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 9.1019, 90);
    private final Pose path1 = poseFactory.of(10.4234, 10.0351, -90);
    private final Pose path1Control1 = poseFactory.of(30.9631, 20.8094, 0);
    private final Pose point2Start = poseFactory.of(10.4234, 10.0351, -90);
    private final Pose point2 = poseFactory.of(53.4289, 116.4017, -90);
    private final Pose point2Control1 = poseFactory.of(24.7573, 109.0054, 0);
    private final Pose point3Start = poseFactory.of(53.4289, 116.4017, -90);
    private final Pose point3 = poseFactory.of(46.5102, 128.2244, 90);
    private final Pose point4Start = poseFactory.of(46.5102, 128.2244, 90);
    private final Pose point4 = poseFactory.of(51.597, 114.1093, -90);
    private final Pose point5Start = poseFactory.of(51.597, 114.1093, -90);
    private final Pose point5 = poseFactory.of(24.7319, 105.8446, 180);
    private final Pose point6Start = poseFactory.of(24.7319, 105.8446, 180);
    private final Pose point6 = poseFactory.of(25.6683, 56.7923, 90);
    private final Pose point7Start = poseFactory.of(25.6683, 56.7923, 90);
    private final Pose point7 = poseFactory.of(58.3575, 26.8298, 90);
    private final Pose point7Control1 = poseFactory.of(38.6199, 23.5468, 0);
    private final Pose point8Start = poseFactory.of(58.3575, 26.8298, 90);
    private final Pose point8 = poseFactory.of(12.5167, 45.9483, 180);
    private final Pose point9Start = poseFactory.of(12.5167, 45.9483, 180);
    private final Pose point9 = poseFactory.of(57.5808, 27.3601, 90);
    private final Pose point10Start = poseFactory.of(57.5808, 27.3601, 90);
    private final Pose point10 = poseFactory.of(12.3572, 96.9344, 90);
    private final Pose point10Control1 = poseFactory.of(10.9561, 32.8511, 0);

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
                follow(follower, path9()),
                follow(follower, path10())
        );
    }

    @Override
    public void runOpMode() {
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

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }

    public Path path10() {
        return Paths.curve(point10Start, point10Control1, point10).linear(point10Start, point10);
    }
}
