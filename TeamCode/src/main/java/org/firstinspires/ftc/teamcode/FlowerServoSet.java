package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Set both flower servos with ONE number from FTC Dashboard, or each with its own number.
 *
 * Dashboard -> Configuration -> FlowerServoSet:
 *   BAR_POS        - the one number (0 to 1). flower1 goes to BAR_POS.
 *   MIRROR         - true:  flower2 goes to 1 - BAR_POS (servos face each other, the usual case)
 *                    false: flower2 goes to BAR_POS too (servos face the same way)
 *   FLOWER2_OFFSET - small fix added to flower2 if the bar twists a little (e.g. 0.02 or -0.02)
 *   SEPARATE       - false: BAR_POS controls both servos (as above)
 *                    true:  flower1 goes to FLOWER1_POS, flower2 goes to FLOWER2_POS.
 *                           BAR_POS, MIRROR and FLOWER2_OFFSET are ignored.
 *                           Starts false every run.
 *   FLOWER1_POS / FLOWER2_POS - the exact position of each servo (0 to 1)
 *   FLOWER1_ON / FLOWER2_ON - false = that servo is limp. Both start false every run.
 *
 * SAFETY: both servos are on one bar, so positions that don't match make them fight.
 *   Disconnect one servo from the bar to find matching positions, then reconnect it.
 *   Press STOP right away if a servo buzzes or the bar twists.
 */
@Config
@TeleOp(name = "Flower Servo Set", group = "Test")
public class FlowerServoSet extends LinearOpMode {

    public static double BAR_POS = 0.5;
    public static boolean MIRROR = true;
    public static double FLOWER2_OFFSET = 0.0;
    public static boolean SEPARATE = false;
    public static double FLOWER1_POS = 0.5;
    public static double FLOWER2_POS = 0.5;
    public static boolean FLOWER1_ON = false;
    public static boolean FLOWER2_ON = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        ServoImplEx flower1 = hardwareMap.get(ServoImplEx.class, Constants.FLOWER1_NAME);
        ServoImplEx flower2 = hardwareMap.get(ServoImplEx.class, Constants.FLOWER2_NAME);
        flower1.setPwmDisable();
        flower2.setPwmDisable();

        // Always start limp, even if the Dashboard switches were left on last time.
        FLOWER1_ON = false;
        FLOWER2_ON = false;
        SEPARATE = false;

        telemetry.addLine("Set BAR_POS in Dashboard, or SEPARATE = true to set each servo. Both servos start OFF (limp).");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double pos1 = clip(SEPARATE ? FLOWER1_POS : BAR_POS);
            double pos2 = clip(SEPARATE
                    ? FLOWER2_POS
                    : (MIRROR ? 1 - BAR_POS : BAR_POS) + FLOWER2_OFFSET);

            set(flower1, FLOWER1_ON, pos1);
            set(flower2, FLOWER2_ON, pos2);

            telemetry.addData("Mode", SEPARATE ? "SEPARATE (each servo)" : "BAR_POS (both servos)");
            telemetry.addData("BAR_POS", "%.3f", BAR_POS);
            telemetry.addData("Mirror", MIRROR);
            telemetry.addData("flower1", "%s  pos %.3f", FLOWER1_ON ? "ON " : "off", pos1);
            telemetry.addData("flower2", "%s  pos %.3f", FLOWER2_ON ? "ON " : "off", pos2);
            telemetry.addData("flower1 + flower2", "%.3f", pos1 + pos2);
            telemetry.addLine("Bar connected: positions must match or the servos fight. STOP if buzzing.");
            telemetry.update();
        }
        flower1.setPwmDisable();
        flower2.setPwmDisable();
    }

    private static void set(ServoImplEx servo, boolean on, double pos) {
        if (on) {
            servo.setPwmEnable();
            servo.setPosition(pos);
        } else {
            servo.setPwmDisable();
        }
    }

    private static double clip(double v) { return Math.max(0, Math.min(1, v)); }
}
