package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.RawPodLocalizer;

/**
 * Shows the robot position from RawPodLocalizer. Motors are not used: push by hand.
 * Keep the robot still during INIT. A (gamepad1) = reset everything to 0 (hold still for 1 s).
 */
@TeleOp(name = "Raw Position Test", group = "Test")
public class RawPositionTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        telemetry.addLine("Calibrating, don't touch the robot");
        telemetry.update();
        RawPodLocalizer localizer = new RawPodLocalizer(hardwareMap,
                org.firstinspires.ftc.teamcode.pedro.Constants.localizerConfig);
        telemetry.addLine("Ready. START, then push by hand. A = zero.");
        telemetry.update();
        waitForStart();

        double zeroForward = localizer.getForwardPod();
        double zeroStrafe = localizer.getStrafePod();
        boolean prevA = false;

        while (opModeIsActive()) {
            localizer.update();
            if (gamepad1.a && !prevA) {
                localizer.reset();
                zeroForward = localizer.getForwardPod();
                zeroStrafe = localizer.getStrafePod();
            }
            prevA = gamepad1.a;

            Pose pose = localizer.pose();
            telemetry.addData("X (in)", "%.2f", pose.x());
            telemetry.addData("Y (in)", "%.2f", pose.y());
            telemetry.addData("Heading (deg)", "%.1f", org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.normalizeDegrees(Math.toDegrees(pose.heading())));
            telemetry.addData("Forward pod (in)", "%.2f", localizer.getForwardPod() - zeroForward);
            telemetry.addData("Strafe pod (in)", "%.2f", localizer.getStrafePod() - zeroStrafe);
            telemetry.addData("Pinpoint X / Y (in)", "%.2f / %.2f", localizer.getPinpointX(), localizer.getPinpointY());
            telemetry.addData("Bad reads", localizer.getBadReads());
            telemetry.addData("Pinpoint status", localizer.getStatus());
            telemetry.addLine("A = zero (hold still)");
            telemetry.update();
        }
    }
}
