package org.firstinspires.ftc.teamcode.teleOp;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TeleOp - Field Centric")
public class PedroPathingTeleOp extends OpMode {
    private Follower follower;

    private boolean pathStarted = false;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
    }

    @Override
    public void loop() {

        if (gamepad1.y) {
            // reset to (10, 8.28, 90)
            follower.setPose(poseFactory.of(10, 8, 90));
        } else if (gamepad1.x) {
            // follow path
            Pose endPose = poseFactory.of(48, 130, 285);
            Pose startPose = follower.pose();
            follower.follow(line(startPose, endPose).linear(startPose, endPose));
            pathStarted = true;
        }

        if (!follower.isBusy()) {
            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x,
                    follower.pose().heading()
            );
            follower.manual(powers);

        }

        follower.update();

        Pose robotPose = follower.pose();
        telemetry.addData("X", robotPose.x());
        telemetry.addData("Y", robotPose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(robotPose.heading()));
        telemetry.update();
    }
}
