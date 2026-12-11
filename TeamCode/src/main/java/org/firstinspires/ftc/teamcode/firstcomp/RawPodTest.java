package org.firstinspires.ftc.teamcode.firstcomp;
import org.firstinspires.ftc.teamcode.Constants;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Raw odometry pod counts straight from the Pinpoint. No Pedro, no offsets, no pod directions set here.
 * Motors are not used: push the robot by hand.
 *
 *   A (gamepad1) - zero the readings
 *
 * Inches = how far each pod WHEEL has rolled since zero. Sign depends on the pod direction
 * saved on the Pinpoint, so compare sizes first.
 */
@TeleOp(name = "Raw Pod Test", group = "Test")
public class RawPodTest extends LinearOpMode {

    // goBILDA 4-bar pod: 2000 counts per turn, 32 mm wheel
    private static final double TICKS_PER_INCH = 2000 / (Math.PI * 32.0) * 25.4;

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class,
                        org.firstinspires.ftc.teamcode.Constants.PINPOINT_NAME);

        telemetry.addLine("Push by hand after START. A = zero.");
        telemetry.update();
        waitForStart();

        pinpoint.update();
        int zeroX = pinpoint.getEncoderX();
        int zeroY = pinpoint.getEncoderY();
        double zeroHeading = pinpoint.getHeading(AngleUnit.DEGREES);
        boolean prevA = false;

        while (opModeIsActive()) {
            pinpoint.update();
            int x = pinpoint.getEncoderX();
            int y = pinpoint.getEncoderY();
            double heading = pinpoint.getHeading(AngleUnit.DEGREES);

            if (gamepad1.a && !prevA) {
                zeroX = x;
                zeroY = y;
                zeroHeading = heading;
            }
            prevA = gamepad1.a;

            telemetry.addData("Forward pod (in)", "%.2f", (x - zeroX) / TICKS_PER_INCH);
            telemetry.addData("Strafe pod (in)", "%.2f", (y - zeroY) / TICKS_PER_INCH);
            telemetry.addData("Heading change (deg)", "%.1f",
                    AngleUnit.normalizeDegrees(heading - zeroHeading));
            telemetry.addData("Raw counts (forward / strafe)", "%d / %d", x - zeroX, y - zeroY);
            telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
            telemetry.addLine("A = zero");
            telemetry.update();
        }
    }
}
