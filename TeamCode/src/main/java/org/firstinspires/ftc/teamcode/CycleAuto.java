package org.firstinspires.ftc.teamcode;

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
 * RED only. Drives every path in CyclePaths at full speed, no buttons.
 *
 *   START    -> flywheel spins up while driving path 1 to the shooting point
 *   SPIN_UP  -> hold there until the flywheel is ready and the robot has stopped
 *   BLOCK_OPEN -> ball block opens, wait BLOCK_OPEN_WAIT_SEC
 *   SHOOTING -> intake + both transfers at TeleOp speed for SHOOT_SEC
 *   DRIVING  -> the rest of the paths (no intake yet)
 *
 * No time limit in the code: the Driver Station's auto timer or Stop ends it.
 */
@Autonomous(name = "Cycle Auto RED", group = "Competition", preselectTeleOp = "Final TeleOp")
public class CycleAuto extends LinearOpMode {
    private enum State { DRIVING, SPIN_UP, BLOCK_OPEN, SHOOTING, DONE }

    // Go to the next path if one never finishes (for example, pressed against the wall)
    private static final double PATH_TIMEOUT_SEC = 5;
    private static final int    SHOOT_AFTER_PATH = 1;   // path 1 ends at the shooting point (57, 9)
    private static final double BLOCK_OPEN_WAIT_SEC = 2.0; // after the ball block opens, before feeding
    private static final double SHOOT_SEC        = 3.5; // how long the intake + transfers feed balls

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
        CyclePaths paths = new CyclePaths(false); // false = red
        all = paths.all();

        telemetry.addLine("RED. Ready");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        ElapsedTime autoTimer = new ElapsedTime();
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
                if (!follower.isBusy() || stateTimer.seconds() > PATH_TIMEOUT_SEC) {
                    if (index + 1 == SHOOT_AFTER_PATH) {
                        follower.hold(all[index].endPose());
                        setState(State.SPIN_UP);
                    } else {
                        nextPath();
                    }
                }
                break;

            case SPIN_UP:
                if (shooter.isReady() && isStopped()) {
                    shooter.openBallBlock();
                    setState(State.BLOCK_OPEN);
                } else if (stateTimer.seconds() > Constants.SPIN_UP_TIMEOUT) {
                    finishShooting(); // never at speed or never stopped: skip shooting
                }
                break;

            case BLOCK_OPEN:
                if (stateTimer.seconds() >= BLOCK_OPEN_WAIT_SEC) {
                    intake.intake(); // TeleOp speeds: intake full power, transfers at TRANSFER_SPEED / TRANSFER2_SPEED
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
        shooter.stop(); // only one shooting stop for now
        nextPath();
    }

    private void nextPath() {
        if (index + 1 < all.length) {
            startPath(index + 1);
        } else {
            follower.hold(all[index].endPose());
            setState(State.DONE);
        }
    }

    private void startPath(int i) {
        index = i;
        follower.follow(all[i]);
        setState(State.DRIVING);
    }

    private void setState(State next) {
        state = next;
        stateTimer.reset();
    }
}
