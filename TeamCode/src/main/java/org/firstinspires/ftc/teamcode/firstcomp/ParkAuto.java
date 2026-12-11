package org.firstinspires.ftc.teamcode.firstcomp;

import org.firstinspires.ftc.teamcode.Constants;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Park only, for when our alliance partner runs the better auto.
 * Drives the paths in ParkPaths, then stops the drive and ends the OpMode. No intake, no shooter.
 * Nothing moves in INIT.
 *
 * Paths go in ParkPaths.java, in RED coordinates. The field is rotated 180 deg for BLUE, so the
 * same moves work on both sides: place the robot at the matching start spot.
 */
@Autonomous(name = "Park Auto", group = "Competition", preselectTeleOp = "Final TeleOp")
public class ParkAuto extends LinearOpMode {
    // Wait this long after START before driving (gives our partner room). 0 = go right away.
    private static final double START_DELAY_SEC = 0.0;
    // Go to the next path if one never finishes (for example, pressed against the wall)
    private static final double PATH_TIMEOUT_SEC = 6.0;

    @Override
    public void runOpMode() {
                telemetry.addLine("Hold still...");
        telemetry.update();
        Follower follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        ParkPaths paths = new ParkPaths();
        Path[] all = paths.all();

        telemetry.addLine("Park. Ready");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        ElapsedTime autoTimer = new ElapsedTime();
        ElapsedTime pathTimer = new ElapsedTime();
        follower.setPose(paths.start());
        follower.update();

        int index = -1; // -1 = waiting for START_DELAY_SEC
        boolean done = false;

        while (opModeIsActive()) {
            follower.update();

            if (index == -1) {
                if (autoTimer.seconds() >= START_DELAY_SEC) {
                    index = 0;
                    follower.follow(all[0]);
                    pathTimer.reset();
                }
            } else if (!done && (!follower.isBusy() || pathTimer.seconds() > PATH_TIMEOUT_SEC)) {
                if (index + 1 < all.length) {
                    index++;
                    follower.follow(all[index]);
                    pathTimer.reset();
                } else {
                    done = true; // parked: end the auto
                }
            }

            Pose pose = follower.pose();
            telemetry.addData("State", index == -1 ? "WAITING" : done ? "PARKED" : "DRIVING");
            telemetry.addData("Path", Math.max(index + 1, 0) + " of " + all.length);
            telemetry.addData("Time (s)", "%.1f", autoTimer.seconds());
            telemetry.addData("X (in)", "%.2f", pose.x());
            telemetry.addData("Y (in)", "%.2f", pose.y());
            telemetry.addData("Heading (deg)", "%.1f", AngleUnit.normalizeDegrees(Math.toDegrees(pose.heading())));
            telemetry.update();

            if (done) break;
        }

        follower.stop();
        telemetry.addLine("Parked. Auto finished.");
        telemetry.update();
    }
}
