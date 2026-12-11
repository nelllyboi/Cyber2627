package org.firstinspires.ftc.teamcode.firstcomp;

import org.firstinspires.ftc.teamcode.Constants;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * BLUE side (paths drawn for blue, no mirroring). Drive path 1, shoot the preloads, then
 * drive the rest of the paths in LeviathanPaths.
 *
 *   DRIVING    -> path 1, flywheel spinning up to START_SHOT_RPM from START
 *   WAIT       -> hold at the end of path 1 until SHOOT_AT_SEC after START and the flywheel is
 *                at speed. If it still isn't at speed by GIVE_UP_AT_SEC, skip the shot.
 *   BLOCK_OPEN -> ball block opens, wait BLOCK_OPEN_WAIT_SEC (same as Cycle Auto)
 *   SHOOTING   -> intake at FEED_POWER (0.8) + both transfers (0.8) for SHOOT_SEC
 *   DRIVING    -> flywheel, intake and transfers off; drive paths 2-3
 *   DONE       -> hold at the end of the last path
 *
 * Nothing moves in INIT except the ball block closing to hold the preloads.
 */
@Autonomous(name = "Leviathan Auto", group = "Competition", preselectTeleOp = "Final TeleOp")
public class LeviathanAuto extends LinearOpMode {
    private enum State { WAIT, BLOCK_OPEN, SHOOTING, DRIVING, DONE }

    private static final int    SHOOT_AFTER_PATH    = 1;    // shoot at the end of path 1
    private static final double SHOOT_AT_SEC        = 8.0;  // earliest shot, seconds after START
    private static final double GIVE_UP_AT_SEC      = 10.0; // not at speed by now: skip the shot, keep driving
    private static final double BLOCK_OPEN_WAIT_SEC = 1.0; // after the ball block opens, before feeding
    private static final double SHOOT_SEC           = 3.5; // how long the intake + transfers feed balls
    private static final double PATH_TIMEOUT_SEC    = 5.0; // go to the next path if one never finishes

    private Follower follower;
    private Shooter shooter;
    private Intake intake;
    private Path[] all;
    private int index = -1; // path being driven (0 = path 1), -1 = not driving yet
    private State state = State.DRIVING;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        telemetry.addLine("Hold still...");
        telemetry.update();
        shooter = new Shooter(hardwareMap);
        shooter.closeBallBlock(); // only thing that moves in INIT: hold the preloads back
        intake = new Intake(hardwareMap);
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        LeviathanPaths paths = new LeviathanPaths();
        all = paths.all();

        telemetry.addLine("Leviathan Auto. Ready");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        autoTimer.reset();
        follower.setPose(paths.start());
        follower.update();
        intake.stopFeed();
        shooter.setTargetRpm(Constants.START_SHOT_RPM); // spins up while driving path 1
        nextPath(); // start path 1

        while (opModeIsActive()) {
            follower.update();
            shooter.update();
            runState();

            Pose pose = follower.pose();
            telemetry.addData("State", state);
            telemetry.addData("Path", Math.max(index + 1, 0) + " of " + all.length);
            telemetry.addData("Time (s)", "%.1f", autoTimer.seconds());
            telemetry.addData("RPM", "%.0f / %.0f", shooter.getCurrentRpm(), shooter.getTargetRpm());
            telemetry.addData("Flywheel ready", shooter.isReady());
            telemetry.addData("X (in)", "%.2f", pose.x());
            telemetry.addData("Y (in)", "%.2f", pose.y());
            telemetry.addData("Heading (deg)", "%.1f", AngleUnit.normalizeDegrees(Math.toDegrees(pose.heading())));
            telemetry.update();
        }

        follower.stop();
        intake.stopFeed();
        shooter.stop();
        shooter.update();
        shooter.closeLog();
    }

    private void runState() {
        switch (state) {
            case WAIT:
                if (autoTimer.seconds() >= SHOOT_AT_SEC && shooter.isReady()) {
                    shooter.openBallBlock();
                    setState(State.BLOCK_OPEN);
                } else if (autoTimer.seconds() >= GIVE_UP_AT_SEC) {
                    finishShooting(); // still not at speed: skip the shot and keep driving
                }
                break;

            case BLOCK_OPEN:
                if (stateTimer.seconds() >= BLOCK_OPEN_WAIT_SEC) {
                    intake.feed(); // intake at FEED_POWER (0.8) + transfer1/transfer2 at 0.8
                    shooter.setFeeding(true);
                    setState(State.SHOOTING);
                }
                break;

            case SHOOTING:
                if (stateTimer.seconds() >= SHOOT_SEC) finishShooting();
                break;

            case DRIVING:
                if (!follower.isBusy() || stateTimer.seconds() > PATH_TIMEOUT_SEC) {
                    if (index + 1 == SHOOT_AFTER_PATH) {
                        follower.hold(all[index].endPose()); // stay put while waiting and shooting
                        setState(State.WAIT);
                    } else {
                        nextPath();
                    }
                }
                break;

            case DONE:
                break;
        }
    }

    private void finishShooting() {
        intake.stopFeed();
        shooter.setFeeding(false);
        shooter.closeBallBlock();
        shooter.stop();
        nextPath();
    }

    private void nextPath() {
        if (index + 1 < all.length) {
            index++;
            follower.follow(all[index]);
            setState(State.DRIVING);
        } else {
            follower.hold(all[index].endPose());
            setState(State.DONE);
        }
    }

    private void setState(State next) {
        state = next;
        stateTimer.reset();
    }
}
