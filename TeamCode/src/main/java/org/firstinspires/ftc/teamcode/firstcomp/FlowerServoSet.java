package org.firstinspires.ftc.teamcode.firstcomp;
import org.firstinspires.ftc.teamcode.Constants;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Set both flower servos with gamepad 1. No Dashboard needed.
 *
 * The servos face opposite ways, so flower2 = 1 - flower1 (they always add to 1).
 * Both turn on at START_POS (0.5) when you press start.
 *
 * Controls (gamepad 1):
 *   dpad down - flower1 -0.01 (flower2 +0.01)
 *   dpad up   - flower1 +0.01 (flower2 -0.01)
 *
 * Press STOP right away if a servo buzzes or the bar twists.
 */
@TeleOp(name = "Flower Servo Set", group = "Test")
public class FlowerServoSet extends LinearOpMode {

    private static final double START_POS = 0.5;
    private static final double STEP = 0.01;

    @Override
    public void runOpMode() {
        ServoImplEx flower1 = hardwareMap.get(ServoImplEx.class, Constants.FLOWER1_NAME);
        ServoImplEx flower2 = hardwareMap.get(ServoImplEx.class, Constants.FLOWER2_NAME);
        // No servo movement during INIT.
        flower1.setPwmDisable();
        flower2.setPwmDisable();

        telemetry.addLine("Press start: both servos go to 0.5. Dpad down/up = -/+ 0.01.");
        telemetry.update();
        waitForStart();

        flower1.setPwmEnable();
        flower2.setPwmEnable();

        double pos = START_POS;
        boolean lastUp = false, lastDown = false;

        while (opModeIsActive()) {
            if (gamepad1.dpad_down && !lastDown) pos -= STEP;
            if (gamepad1.dpad_up && !lastUp) pos += STEP;
            pos = Math.max(0, Math.min(1, pos));
            lastDown = gamepad1.dpad_down;
            lastUp = gamepad1.dpad_up;

            flower1.setPosition(pos);
            flower2.setPosition(1 - pos);

            telemetry.addData("flower1", "%.2f", pos);
            telemetry.addData("flower2", "%.2f", 1 - pos);
            telemetry.addLine("Dpad down = -0.01, dpad up = +0.01. STOP if buzzing.");
            telemetry.update();
        }
        flower1.setPwmDisable();
        flower2.setPwmDisable();
    }
}