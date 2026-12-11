package org.firstinspires.ftc.teamcode.firstcomp;

import org.firstinspires.ftc.teamcode.Constants;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Drives every path in CyclePaths, no buttons. Written in RED coordinates, but the field is
 * rotated 180 deg for BLUE, so the same moves work on both sides: just place the robot at the
 * matching start spot (same spot relative to our own walls).
 *
 *   START      -> flywheel turns on and stays on until the last shot. Intake/transfers OFF.
 *   SPIN_UP    -> at (57, 9): open the ball block as soon as the flywheel is at speed
 *                (no wait for the robot to settle). Normally instant after the first shot.
 *   BLOCK_OPEN -> wait BLOCK_OPEN_WAIT_SEC (1 s), then feed
 *   SHOOTING   -> intake at FEED_POWER (0.8) + both transfers (0.8) for SHOOT_SEC
 *   DRIVING    -> after the first shot, intake + transfers run while driving
 *   Path 7 (corner -> (57, 9)): intake and transfers stop as soon as path 7 ends.
 *   After path 9 -> repeat SPIN_UP / BLOCK_OPEN / SHOOTING
 *   After the last shot the intake stays off (park).
 *
 * No time limit in the code: the Driver Station's auto timer or Stop ends it.
 */
@Autonomous(name = "Cycle Auto", group = "Competition", preselectTeleOp = "Final TeleOp")
public class CycleAuto extends LinearOpMode {
    private enum State { DRIVING, SPIN_UP, BLOCK_OPEN, SHOOTING, DONE }

    // Go to the next path if one never finishes (for example, pressed against the wall)
    private static final double PATH_TIMEOUT_SEC = 5;
    // Corner intake: if balls block the robot, give up on the path and back out sooner.
    // Path 4 is ~49 in at slow speed (~1.5 s with no balls), so it needs a bit more than path 6 (~16 in).
    private static final double PATH_4_TIMEOUT_SEC = 2.5; // (57, 9) -> corner (8, 9)
    private static final double PATH_6_TIMEOUT_SEC = 1.5; // (24, 9) -> corner (8, 9)
    private static final int    FIRST_SHOOT_AFTER_PATH = 1; // initial shot at (57, 9)
    private static final int    SECOND_SHOOT_AFTER_PATH = 9; // path 9 returns to (57, 9)
    private static final double BLOCK_OPEN_WAIT_SEC = 1.0; // after the ball block opens, before feeding (2026-12-06; was 0, originally 2.0)
    private static final double SHOOT_SEC        = 3.5; // how long the intake + transfers feed balls
    private static final int    RETURN_PATH = 7; // path 7 = corner (8, 9) -> (57, 9): intake off at the end
    // Corner intake paths driven slowly, like TeleOp slow mode:
    // path 4 = (57, 9) -> corner (8, 9), path 5 = out to (24, 9), path 6 = back to (8, 9)
    private static final int[]  SLOW_PATHS = {4, 5, 6};
    private static final double SLOW_PATH_SPEED = Constants.SLOW_MODE; // fraction of full speed (0.4)

    // "Stopped" = slower than both of these for STOPPED_HOLD_SEC
    private static final double STOPPED_IN_PER_SEC  = 1.0;
    private static final double STOPPED_DEG_PER_SEC = 5.0;
    private static final double STOPPED_HOLD_SEC    = 0.25;

    private Follower follower;
    private Shooter shooter;
    private Intake intake;
    private Path[] all;
    private int index = 0; // path being driven (0 = path 1)
    private State state = State.DRIVING;
    private boolean collecting = false; // true between the first and last shot
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime stoppedTimer = new ElapsedTime(); // time since the robot last moved

    @Override
    public void runOpMode() {
        telemetry.addLine("Hold still...");
        telemetry.update();
        shooter = new Shooter(hardwareMap);
        shooter.closeBallBlock(); // only thing that moves in INIT: hold the preloads back
        intake = new Intake(hardwareMap);
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        CyclePaths paths = new CyclePaths(false); // red coordinates, also used on blue (field is rotated 180 deg)
        all = paths.all();
        // maxPathSpeed is a fraction of full speed (0-1), applied only while these paths run
        for (int p : SLOW_PATHS) {
            all[p - 1] = all[p - 1].with(org.firstinspires.ftc.teamcode.pedro.Constants
                    .foresightConfig.maxPathSpeed.at(SLOW_PATH_SPEED));
        }

        telemetry.addLine("Ready");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        ElapsedTime autoTimer = new ElapsedTime();
        intake.stopFeed(); // nothing runs until the preloads are shot
        shooter.setTargetRpm(Constants.START_SHOT_RPM);
        stoppedTimer.reset();
        follower.setPose(paths.start());
        follower.update();
        startPath(0);

        while (opModeIsActive()) {
            follower.update();
            shooter.update();
            updateStopped();
            runState();

            Pose pose = follower.pose();
            telemetry.addData("State", state);
            telemetry.addData("Collecting", collecting);
            telemetry.addData("Path", Math.min(index + 1, all.length) + " of " + all.length);
            telemetry.addData("Time (s)", "%.1f", autoTimer.seconds());
            telemetry.addData("RPM", "%.0f / %.0f", shooter.getCurrentRpm(), shooter.getTargetRpm());
            telemetry.addData("Flywheel ready", shooter.isReady());
            telemetry.addData("Robot stopped", isStopped());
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
            case DRIVING:
                if (!follower.isBusy() || stateTimer.seconds() > timeoutFor(index + 1)) {
                    int completedPath = index + 1;
                    if (completedPath == FIRST_SHOOT_AFTER_PATH) {
                        follower.hold(all[index].endPose());
                        setState(State.SPIN_UP); // intake already off
                    } else if (completedPath == SECOND_SHOOT_AFTER_PATH) {
                        follower.hold(all[index].endPose());
                        setState(State.SPIN_UP); // intake already off since path 7
                    } else {
                        if (completedPath == RETURN_PATH) collecting = false; // back at (57, 9)
                        nextPath();
                    }
                }
                break;

            case SPIN_UP:
                if (shooter.isReady()) { // shoot right away, don't wait for the robot to settle
                    shooter.openBallBlock();
                    setState(State.BLOCK_OPEN);
                } else if (stateTimer.seconds() > Constants.SPIN_UP_TIMEOUT) {
                    finishShooting(); // never at speed or never stopped: skip shooting
                }
                break;

            case BLOCK_OPEN:
                if (stateTimer.seconds() >= BLOCK_OPEN_WAIT_SEC) {
                    intake.feed(); // intake at FEED_POWER (0.8) + transfer1/transfer2 at 0.8 push balls into the flywheel
                    shooter.setFeeding(true);
                    setState(State.SHOOTING);
                }
                break;

            case SHOOTING:
                if (stateTimer.seconds() >= SHOOT_SEC) finishShooting();
                break;

            case DONE:
                break;
        }
    }

    /** How long path n (1-based) may run before we give up and start the next one. */
    private double timeoutFor(int path) {
        if (path == 4) return PATH_4_TIMEOUT_SEC;
        if (path == 6) return PATH_6_TIMEOUT_SEC;
        return PATH_TIMEOUT_SEC;
    }

    private void updateStopped() {
        Velocity v = follower.velocity();
        boolean moving = Math.hypot(v.vx, v.vy) > STOPPED_IN_PER_SEC
                || Math.abs(Math.toDegrees(v.omega)) > STOPPED_DEG_PER_SEC;
        if (moving) stoppedTimer.reset();
    }

    private boolean isStopped() {
        return stoppedTimer.seconds() >= STOPPED_HOLD_SEC;
    }

    private void finishShooting() {
        intake.stopFeed();
        shooter.setFeeding(false);
        shooter.closeBallBlock();
        // Start collecting after the first shot; stay off after the last one.
        collecting = index + 1 == FIRST_SHOOT_AFTER_PATH;
        // Flywheel keeps spinning between shots so the second shot is instant; off after the last.
        if (!collecting) shooter.stop();
        nextPath();
    }

    private void nextPath() {
        if (index + 1 < all.length) {
            startPath(index + 1);
        } else {
            intake.stopFeed();
            follower.hold(all[index].endPose());
            setState(State.DONE);
        }
    }

    private void startPath(int i) {
        index = i;
        follower.follow(all[i]);
        if (collecting) intake.intake(); else intake.stopFeed();
        setState(State.DRIVING);
    }

    private void setState(State next) {
        state = next;
        stateTimer.reset();
    }
}