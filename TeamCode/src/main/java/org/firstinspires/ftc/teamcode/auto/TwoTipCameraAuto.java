package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.utils.CameraUtils;

@Autonomous(name = "CameraTwoTip", group = "Autonomous")
public class TwoTipCameraAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(61.75, 7.75, 90);
    private final Pose path1 = poseFactory.of(61.75, 16.75, 90);
    private final Pose point2Start = poseFactory.of(61.75, 16.75, 90);
    private final Pose point2 = poseFactory.of(10.75, 10.75, -90);
    private final Pose point3Start = poseFactory.of(10.75, 10.75, -90);
    private final Pose point3 = poseFactory.of(16.75, 46.75, 180);
    private final Pose point4Start = poseFactory.of(16.75, 46.75, 180);
    private final Pose point4 = poseFactory.of(52.75, 115.75, -90);
    private final Pose point4Control1 = poseFactory.of(28.75, 100.75, 0);
    private final Pose point5Start = poseFactory.of(52.75, 115.75, 90);
    private final Pose point5 = poseFactory.of(46.75, 127.75, 90);
    private final Pose point6Start = poseFactory.of(46.75, 127.75, 90);
    private final Pose point6 = poseFactory.of(10.75, 115.75, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
//                conditional(()-> false,
                conditional(() -> CameraUtils.isHiveTipped(),
                            sequential(
                                    follow(follower, path4())
                            ),
                            sequential(
                                    follow(follower, Paths.line(poseFactory.of(16.1122, 46.6586, 180), poseFactory.of(62.1094, 17.1018, -90))
                                            .linear(poseFactory.of(16.1122, 46.6586, 180), poseFactory.of(62.1094, 17.1018, -90)))
                            )
                        )
//                follow(follower, path4()),
//                follow(follower, path5()),
//                follow(follower, path6())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        CameraUtils.init(hardwareMap, telemetry);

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
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }
}
