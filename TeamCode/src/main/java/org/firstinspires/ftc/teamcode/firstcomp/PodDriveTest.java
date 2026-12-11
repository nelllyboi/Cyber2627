package org.firstinspires.ftc.teamcode.firstcomp;
import org.firstinspires.ftc.teamcode.Constants;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Drives 30 in out and back and shows the raw pods next to Pedro's position.
 * Nothing moves until a button is pressed (gamepad1).
 *
 *   A = forward 30, then back        X = left 30, then back
 *   Y = full Pinpoint reset (hold the robot still)
 *   B = stop the drive
 *
 * Distances come from the pod wheels, so a run stops if the pod isn't counting.
 */
@TeleOp(name = "Pod Drive Test", group = "Test")
public class PodDriveTest extends LinearOpMode {
    private static final double TARGET_IN = 30;
    private static final double DRIVE_POWER = 0.3;
    private static final double STRAFE_POWER = 0.4;
    private static final double LEG_TIMEOUT_SEC = 5;
    private static final double NO_COUNT_SEC = 1.0; // pod must have moved by now
    private static final double NO_COUNT_IN = 1.0;
    private static final double SETTLE_SEC = 1.0;
    private static final long RESET_MS = 1000;
    // goBILDA 4-bar pod: 2000 counts per turn, 32 mm wheel
    private static final double TICKS_PER_INCH = 2000 / (Math.PI * 32.0) * 25.4;

    private PinpointLocalizer localizer;
    private GoBildaPinpointDriver pinpoint;
    private Drivetrain drivetrain;
    private final List<String> results = new ArrayList<>();
    private double zeroForward, zeroStrafe;
    private String startLine = "";

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry.addLine("Hold still...");
        telemetry.update();
        drivetrain = new Drivetrain(hardwareMap);
        localizer = new PinpointLocalizer(hardwareMap,
                org.firstinspires.ftc.teamcode.pedro.Constants.localizerConfig);
        // Same device Pedro uses, so the raw counts match Pedro's position
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.PINPOINT_NAME);
        Thread.sleep(RESET_MS);
        telemetry.addLine("Ready. Clear 4 ft in front and to the left. Press START.");
        telemetry.update();
        waitForStart();

        zero();
        boolean prevA = false, prevX = false, prevY = false;
        while (opModeIsActive()) {
            boolean a = gamepad1.a, x = gamepad1.x, y = gamepad1.y;
            if (a && !prevA) runTest(true);
            else if (x && !prevX) runTest(false);
            else if (y && !prevY) {
                pinpoint.resetPosAndIMU();
                sleep(RESET_MS);
                zero();
                results.clear();
                results.add("Full Pinpoint reset done");
            }
            prevA = a;
            prevX = x;
            prevY = y;
            localizer.update();
            show("A = forward/back  X = left/back  Y = full reset");
        }
        drivetrain.stop();
    }

    /** Same start as Pedro's Pose Test. */
    private void zero() {
        localizer.setPose(Pose.zero());
        sleep(100);
        localizer.update();
        zeroForward = forwardPod();
        zeroStrafe = strafePod();
        startLine = String.format(Locale.US, "Start: X %.1f  Y %.1f  H %.1f",
                localizer.pose().x(), localizer.pose().y(), headingDeg());
    }

    private void runTest(boolean forward) {
        results.clear();
        zero();
        if (leg(forward, 1)) {
            record(forward ? "FORWARD" : "LEFT");
            if (leg(forward, -1)) record("BACK AT START");
        }
        drivetrain.stop();
    }

    /** One 30 in leg. sign 1 = out, -1 = return. Returns false if it was stopped early. */
    private boolean leg(boolean forward, int sign) {
        double start = forward ? forwardPod() : strafePod();
        double goal = sign > 0 ? TARGET_IN : 0;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive()) {
            localizer.update();
            double zero = forward ? zeroForward : zeroStrafe;
            double now = forward ? forwardPod() : strafePod();
            if (sign * (now - zero - goal) >= 0) break;
            if (gamepad1.b) return abort("Stopped with B");
            if (timer.seconds() > LEG_TIMEOUT_SEC) return abort("Took too long");
            if (timer.seconds() > NO_COUNT_SEC && sign * (now - start) < NO_COUNT_IN) {
                return abort((forward ? "Forward" : "Strafe") + " pod not counting, or counting backwards");
            }
            // Drivetrain strafe + is right
            drivetrain.drive(forward ? sign * DRIVE_POWER : 0, forward ? 0 : -sign * STRAFE_POWER, 0);
            show("DRIVING. B = stop");
        }
        drivetrain.stop();
        timer.reset();
        while (opModeIsActive() && timer.seconds() < SETTLE_SEC) {
            localizer.update();
            show("Stopping...");
        }
        return opModeIsActive();
    }

    private boolean abort(String why) {
        drivetrain.stop();
        record("STOPPED EARLY: " + why);
        return false;
    }

    private void record(String name) {
        results.add(name);
        results.add(line());
    }

    private String line() {
        return String.format(Locale.US, "Pods: fwd %.1f  strafe %.1f | Pedro: X %.1f  Y %.1f  H %.1f",
                forwardPod() - zeroForward, strafePod() - zeroStrafe,
                localizer.pose().x(), localizer.pose().y(), headingDeg());
    }

    private void show(String top) {
        telemetry.addLine(top);
        telemetry.addLine(startLine);
        for (String r : results) telemetry.addLine(r);
        telemetry.addLine("NOW");
        telemetry.addLine(line());
        telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
        telemetry.update();
    }

    private double forwardPod() { return pinpoint.getEncoderX() / TICKS_PER_INCH; }
    private double strafePod()  { return pinpoint.getEncoderY() / TICKS_PER_INCH; }
    private double headingDeg() { return AngleUnit.normalizeDegrees(Math.toDegrees(localizer.pose().heading())); }
}
