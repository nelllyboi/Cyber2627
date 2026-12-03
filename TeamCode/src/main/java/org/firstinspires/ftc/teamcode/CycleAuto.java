package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * RED only. Drives every path in CyclePaths back to back, at full speed, no buttons.
 * Driving only for now: no shooter or intake.
 */
@Autonomous(name = "Cycle Auto RED", group = "Competition", preselectTeleOp = "Final TeleOp")
public class CycleAuto extends LinearOpMode {
    // Go to the next path if one never finishes (for example, pressed against the wall)
    private static final double PATH_TIMEOUT_SEC = 5;

    @Override
    public void runOpMode() {
        telemetry.addLine("Hold still...");
        telemetry.update();
        Follower follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        CyclePaths paths = new CyclePaths(false); // false = red
        Path[] all = paths.all();

        telemetry.addLine("RED. Ready");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        follower.setPose(paths.start());
        follower.update();
        ElapsedTime autoTimer = new ElapsedTime();
        ElapsedTime pathTimer = new ElapsedTime();
        int index = 0;
        follower.follow(all[index]);

        while (opModeIsActive() && autoTimer.seconds() < Constants.AUTO_STOP_TIME) {
            follower.update();
            boolean finished = !follower.isBusy() || pathTimer.seconds() > PATH_TIMEOUT_SEC;
            if (finished && index < all.length) {
                index++;
                if (index < all.length) {
                    follower.follow(all[index]);
                    pathTimer.reset();
                } else {
                    follower.hold(all[all.length - 1].endPose());
                }
            }

            Pose pose = follower.pose();
            telemetry.addData("Path", index < all.length ? (index + 1) + " of " + all.length : "done");
            telemetry.addData("Time (s)", "%.1f", autoTimer.seconds());
            telemetry.addData("X (in)", "%.2f", pose.x());
            telemetry.addData("Y (in)", "%.2f", pose.y());
            telemetry.addData("Heading (deg)", "%.1f", AngleUnit.normalizeDegrees(Math.toDegrees(pose.heading())));
            telemetry.update();
        }
        follower.stop();
    }
}
