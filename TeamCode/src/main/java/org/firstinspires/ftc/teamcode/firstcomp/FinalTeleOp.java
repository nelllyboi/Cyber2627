package org.firstinspires.ftc.teamcode.firstcomp;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.FlywheelPIDF;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Final TeleOp for Cyber2627.
 *
 * Driver 1 (gamepad1) drives, intakes and shoots:
 *   Left stick Y    - forward / back (max MAX_DRIVE_POWER)
 *   Left stick X    - strafe
 *   Right stick X   - turn (max TURN_SENSITIVITY)
 *   Right bumper    - hold for slow mode (SLOW_MODE, slows drive, strafe and turning)
 *                     Slow mode also turns on by itself while driver 1 holds LT (intake)
 *                     or LB (transfer).
 *   EVERYTHING IS MANUAL: each mechanism has its own button and nothing
 *   starts, stops or moves by itself. Combine buttons freely.
 *   Left trigger    - hold: intake motor
 *   Left bumper     - hold: both transfer motors (feed shots)
 *   Right trigger   - hold: flywheel at shot RPM ("SHOOTER: READY" on top of telemetry when at speed)
 *                     With RT and Y off, the flywheel idles at FLYWHEEL_IDLE_RPM (0 = stops).
 *   Dpad Up / Down  - shot RPM +/- RPM_STEP (between 0 and TELEOP_MAX_RPM)
 *   Dpad Left       - reset shot RPM to TELEOP_SHOT_RPM
 *   Y               - toggle flywheel spinning at shot RPM without holding RT
 *                     (no feeding; for PIDF tuning and pre-spinning)
 *   X               - toggle ALL OFF: flywheel, intake, transfer1 and transfer2 stop and
 *                     ignore their buttons (no idle either). Press X again to turn them back on.
 *
 * PIDF tuning (same as the Nov 11 TeleOp): open FTC Dashboard
 * (http://192.168.43.1:8080/dash), graph Target RPM / Current RPM / Error RPM,
 * and edit kP/kS/kV/kA under FlywheelPIDF in the Configuration tab (save each edit).
 *
 * Driving is robot-centric: forward is always the way the robot faces.
 *   No rumble (our controllers don't have it): the first telemetry line shows shooter status.
 *
 * Driver 2 (gamepad2):
 *   A               - ball block OPEN + intake idle OFF
 *   B               - ball block CLOSED + intake idle back ON (starts CLOSED, idle ON at START)
 *   Left trigger    - hold: intake motor (same as driver 1 LT)
 *   Left bumper     - hold: both transfer motors (same as driver 1 LB)
 *   Y               - hold: intake + both transfer motors (same speeds as LT + LB)
 *   Right trigger   - hold: intake motor REVERSED (spit balls out / unjam)
 *   Right bumper    - hold: both transfer motors REVERSED
 *   (Reverse wins if forward is held at the same time.)
 *
 * Every stick input is: deadzone -> response curve (DRIVE_MIN_POWER, DRIVE_CURVE) -> scale.
 * The robot starts moving just past the deadzone and reaches full power at the edge.
 *
 * Nothing moves during INIT (G403). All numbers live in Constants.java.
 */
@TeleOp(name = "Final TeleOp", group = "Competition")
public class FinalTeleOp extends LinearOpMode {


    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;

    // Driver 1 state
    private boolean slowMode = false;
    private boolean intakeOn = false;     // LT on either gamepad or driver 2 Y held
    private boolean transfer1On = false;  // LB on either gamepad or driver 2 Y held
    private boolean transfer2On = false;  // LB on either gamepad or driver 2 Y held
    private boolean intakeReverse = false;   // driver 2 RT held
    private boolean transferReverse = false; // driver 2 RB held
    private boolean flywheelOn = false;  // RT held or Y toggle
    private boolean blockOpen = false; // ball block: A = open, B = closed
    private boolean intakeIdleOn = true; // slow intake roll when no intake button is held: A = off, B = on
    private double shotRpm = Constants.TELEOP_SHOT_RPM; // changed with dpad up/down/left

    // Previous-loop values, for edge detection (react to the change, not every loop)
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevY = false;
    private boolean flywheelToggle = false; // Y: keep the flywheel spinning without RT
    private boolean prevX = false;
    private boolean allOff = false; // X: flywheel, intake and both transfers forced off

    private final ElapsedTime telemetryTimer = new ElapsedTime(); // see TELEMETRY_INTERVAL_MS

    // Drive smoothing (see DRIVE_RAMP_PER_SEC): last powers sent and the time since then.
    private double rampForward = 0, rampStrafe = 0, rampTurn = 0;
    private final ElapsedTime rampTimer = new ElapsedTime();


    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(Constants.TELEMETRY_INTERVAL_MS);

        // Bulk reads: all encoder reads from a hub in one loop share a single hub command,
        // so the loop runs faster and the flywheel controller reacts sooner.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drivetrain = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);

        telemetry.addLine("Ready. Nothing moves until START.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            handleDriver1();
            handleDriver2();

            shooter.update();
            // Telemetry is slow, so only send it every TELEMETRY_INTERVAL_MS.
            if (telemetryTimer.milliseconds() >= Constants.TELEMETRY_INTERVAL_MS) {
                telemetryTimer.reset();
                sendTelemetry();
            }
        }

        drivetrain.stop();
        intake.stopFeed();
        shooter.stop();
        shooter.update();
        shooter.closeLog();
    }

    // ---------------------------------------------------------------------
    // Driver 1
    // ---------------------------------------------------------------------

    private void handleDriver1() {
        driveFromSticks();
        adjustShotRpm();
        intakeAndShoot();
    }

    /** Dpad up/down: shot RPM +/- RPM_STEP (once per press). Dpad left: reset. */
    private void adjustShotRpm() {
        if (gamepad1.dpad_up && !prevDpadUp) {
            shotRpm = Math.min(shotRpm + Constants.RPM_STEP, Constants.TELEOP_MAX_RPM);
        }
        if (gamepad1.dpad_down && !prevDpadDown) {
            shotRpm = Math.max(shotRpm - Constants.RPM_STEP, 0);
        }
        if (gamepad1.dpad_left) {
            shotRpm = Constants.TELEOP_SHOT_RPM;
        }
        prevDpadUp = gamepad1.dpad_up;
        prevDpadDown = gamepad1.dpad_down;
    }

    private void driveFromSticks() {
        // Slow mode: RB, or while driver 1 runs the intake (LT) or transfer (LB).
        slowMode = gamepad1.right_bumper
                || gamepad1.left_trigger > Constants.TRIGGER_THRESHOLD
                || gamepad1.left_bumper;

        // Stick up is negative on the gamepad, so flip Y.
        double forward = shape(-gamepad1.left_stick_y) * Constants.MAX_DRIVE_POWER;
        double strafe  = shape(gamepad1.left_stick_x)  * Constants.MAX_DRIVE_POWER;
        double turn    = shape(gamepad1.right_stick_x) * Constants.TURN_SENSITIVITY;
        if (Constants.INVERT_FORWARD) forward = -forward;
        if (Constants.INVERT_STRAFE)  strafe  = -strafe;
        if (Constants.INVERT_TURN)    turn    = -turn;

        if (slowMode) {
            // Slow mode slows driving, strafing and turning.
            forward *= Constants.SLOW_MODE;
            strafe  *= Constants.SLOW_MODE;
            turn    *= Constants.SLOW_MODE;
        }

        // Same speed at any battery level (battery read by the shooter once per loop).
        double driveScale = driveVoltageScale();
        forward *= driveScale;
        strafe  *= driveScale;
        turn    *= driveScale;

        // Smooth the start: power can only rise DRIVE_RAMP_PER_SEC per second.
        double maxStep = Constants.DRIVE_RAMP_PER_SEC * Math.min(rampTimer.seconds(), 0.1);
        rampTimer.reset();
        rampForward = ramp(rampForward, forward, maxStep);
        rampStrafe  = ramp(rampStrafe,  strafe,  maxStep);
        rampTurn    = ramp(rampTurn,    turn,    maxStep);

        drivetrain.drive(rampForward, rampStrafe, rampTurn);
    }

    /** DRIVE_NOMINAL_VOLTAGE / battery voltage, or 1 when off or the reading is bad. */
    private double driveVoltageScale() {
        if (!Constants.DRIVE_VOLTAGE_COMP) return 1.0;
        double volts = shooter.getBatteryVoltage();
        if (volts < 6.0) return 1.0; // bad/zero reading (happens at stop): don't jump
        return Constants.DRIVE_NOMINAL_VOLTAGE / volts;
    }

    /**
     * Move from current toward target. Speeding up is limited to maxStep per loop;
     * slowing down, stopping or reversing toward 0 happens right away.
     * DRIVE_RAMP_PER_SEC <= 0 turns smoothing off.
     */
    private static double ramp(double current, double target, double maxStep) {
        if (Constants.DRIVE_RAMP_PER_SEC <= 0) return target;
        boolean speedingUp = Math.abs(target) > Math.abs(current) && Math.signum(target) != -Math.signum(current);
        if (!speedingUp) {
            // Slowing down or changing direction: drop to the target (or to 0 first when reversing).
            return Math.signum(target) == -Math.signum(current) && current != 0 ? 0 : target;
        }
        return current + Math.max(-maxStep, Math.min(maxStep, target - current));
    }

    private void intakeAndShoot() {
        // Y: toggle the flywheel on/off (same as holding RT)
        if (gamepad1.y && !prevY) {
            flywheelToggle = !flywheelToggle;
        }
        prevY = gamepad1.y;

        // X: toggle ALL OFF (flywheel, intake, transfer1, transfer2)
        if (gamepad1.x && !prevX) {
            allOff = !allOff;
            if (allOff) flywheelToggle = false; // don't jump back to full speed when turned back on
        }
        prevX = gamepad1.x;

        // Either driver: LT = intake, LB = both transfers.
        // Driver 2 Y = intake + both transfers.
        // Driver 2 RT reverses the intake, RB reverses both transfers.
        intakeOn        = gamepad1.left_trigger > Constants.TRIGGER_THRESHOLD
                       || gamepad2.left_trigger > Constants.TRIGGER_THRESHOLD
                       || gamepad2.y;
        transfer1On     = gamepad1.left_bumper || gamepad2.left_bumper || gamepad2.y;
        transfer2On     = gamepad1.left_bumper || gamepad2.left_bumper || gamepad2.y;
        intakeReverse   = gamepad2.right_trigger > Constants.TRIGGER_THRESHOLD;
        transferReverse = gamepad2.right_bumper;
        flywheelOn = gamepad1.right_trigger > Constants.TRIGGER_THRESHOLD || flywheelToggle;

        // Ball block: ONLY driver 2's A and B move it.
        // Driver 2 A also stops the intake idle; B turns it back on.
        if (gamepad2.a) {
            blockOpen = true;
            intakeIdleOn = false;
        } else if (gamepad2.b) {
            blockOpen = false;
            intakeIdleOn = true;
        }
        if (blockOpen) {
            shooter.openBallBlock();
        } else {
            shooter.closeBallBlock();
        }

        // Off = idle speed (FLYWHEEL_IDLE_RPM, 0 = stop) so the next spin-up is shorter.
        shooter.setTargetRpm(flywheelOn ? shotRpm : Math.max(0, Constants.FLYWHEEL_IDLE_RPM));

        // Each motor follows only its own buttons (see above).
        // Reverse wins if forward is held at the same time.
        // With neither intake button held, the intake idles slowly (INTAKE_IDLE_POWER).
        if (intakeReverse) {
            intake.setIntakeDirection(-1);
        } else if (intakeOn) {
            intake.setIntakePower(Constants.TELEOP_INTAKE_POWER); // 0.8 while held
        } else {
            if (intakeIdleOn) {
                intake.setIntakeIdle();
            } else {
                intake.setIntakeDirection(0);
            }
        }
        intake.setTransfer1Direction(transferReverse ? -1 : transfer1On ? 1 : 0);
        intake.setTransfer2Direction(transferReverse ? -1 : transfer2On ? 1 : 0);
        shooter.setFeeding((transfer1On || transfer2On) && !transferReverse); // CSV log marks when a transfer is pushing

        // X ALL OFF wins over every button above (ball block still follows driver 2 A/B).
        if (allOff) {
            intakeOn = transfer1On = transfer2On = intakeReverse = transferReverse = flywheelOn = false;
            shooter.setTargetRpm(0);
            intake.stopFeed();
            shooter.setFeeding(false);
        }
    }

    // ---------------------------------------------------------------------
    // Driver 2 (gamepad2) - TODO
    // Planned: RPM offsets, calibration, failsafes. Read gamepad2 here and use
    // the same edge-detection pattern as prevDpadUp above.
    // ---------------------------------------------------------------------

    private void handleDriver2() {
    }

    // ---------------------------------------------------------------------
    // Helpers
    // ---------------------------------------------------------------------

    /**
     * Deadzone, then the response curve, keeping the sign:
     * just past the deadzone = DRIVE_MIN_POWER, full stick = 1.0.
     */
    private static double shape(double value) {
        double mag = Math.abs(value);
        if (mag < Constants.DEADZONE) return 0;
        double t = Math.min(1.0, (mag - Constants.DEADZONE) / (1.0 - Constants.DEADZONE));
        double out = Constants.DRIVE_MIN_POWER
                + (1.0 - Constants.DRIVE_MIN_POWER) * Math.pow(t, Constants.DRIVE_CURVE);
        return Math.copySign(out, value);
    }

    /** One line for the drivers: is it safe to feed a ball? */
    private String shooterStatus() {
        if (allOff) return "ALL OFF (X to turn back on)";
        if (!flywheelOn) {
            return shooter.getTargetRpm() > 0
                    ? String.format(java.util.Locale.US, "idle (%.0f RPM)", shooter.getCurrentRpm())
                    : "off";
        }
        if (shooter.isReady()) return "READY - SHOOT";
        return String.format(java.util.Locale.US, "spinning up %.0f / %.0f", shooter.getCurrentRpm(), shotRpm);
    }

    private void sendTelemetry() {
        telemetry.addData("SHOOTER", shooterStatus());
        telemetry.addData("Flywheel mode", shooter.getMode());
        telemetry.addData("Bang-bang active (1/0)", "BANG-BANG".equals(shooter.getMode()) ? 1 : 0); // number so Dashboard can graph it
        telemetry.addData("Current RPM", shooter.getCurrentRpm());
        telemetry.addData("Raw RPM", shooter.getRawRpm());
        telemetry.addData("Kalman on", Constants.USE_KALMAN);
        telemetry.addData("Kalman gain", shooter.getKalmanGain());
        // Shot meter: shoot one ball, read these three
        telemetry.addData("LAST SHOT lowest RPM", shooter.getLastLowestRpm());
        telemetry.addData("LAST SHOT recovery (s)", shooter.getLastRecoverSec());
        telemetry.addData("LAST SHOT overshoot (RPM)", shooter.getLastOvershootRpm());
        telemetry.addData("LAST SHOT full power (s)", shooter.getLastBangSec());
        telemetry.addData("Bang-bang triggers", shooter.getBangTriggers());
        telemetry.addData("Shots measured", shooter.getShotsMeasured());
        telemetry.addData("CSV log", shooter.getLogPath());
        telemetry.addData("CSV rows", shooter.getLogRows());
        telemetry.addData("Drive mode", "ROBOT-CENTRIC");
        telemetry.addData("Slow mode", slowMode ? "ON" : "OFF");
        telemetry.addData("Drive voltage scale", driveVoltageScale());
        telemetry.addData("Intake (LT / D2 Y / D2 RT rev)", intakeReverse ? "REVERSE" : intakeOn ? "ON" : intakeIdleOn ? "idle" : "off (D2 A)");
        telemetry.addData("Transfer1 (LB / D2 Y / D2 RB rev)", transferReverse ? "REVERSE" : transfer1On ? "ON" : "off");
        telemetry.addData("Transfer2 (LB / D2 Y / D2 RB rev)", transferReverse ? "REVERSE" : transfer2On ? "ON" : "off");
        telemetry.addData("Flywheel (RT / Y)", flywheelOn ? "ON" : "idle");
        telemetry.addData("Idle RPM", Constants.FLYWHEEL_IDLE_RPM);
        telemetry.addData("Shot RPM (dpad)", shotRpm);
        telemetry.addData("Target RPM", shooter.getTargetRpm());
        telemetry.addData("Flywheel on (Y)", flywheelToggle);
        // Plain numbers (no format strings) so FTC Dashboard can graph them
        telemetry.addData("Error RPM", shooter.getTargetRpm() > 0
                ? shooter.getTargetRpm() - shooter.getCurrentRpm() : 0);
        telemetry.addData("Flywheel current (A)", shooter.getFlywheelCurrent());
        telemetry.addData("Encoder (ticks/s)", shooter.getEncoderTicksPerSec());
        telemetry.addData("Encoder position (ticks)", shooter.getEncoderPosition());
        telemetry.addData("Flywheel power", shooter.getPower());
        telemetry.addData("Battery (V)", shooter.getBatteryVoltage());

        // Current draw of every motor (amps). Plain numbers so Dashboard can graph them.
        if (Constants.SHOW_MOTOR_CURRENT) {
            double fl = drivetrain.getFrontLeftCurrent();
            double fr = drivetrain.getFrontRightCurrent();
            double bl = drivetrain.getBackLeftCurrent();
            double br = drivetrain.getBackRightCurrent();
            double in = intake.getIntakeCurrent();
            double t1 = intake.getTransfer1Current();
            double t2 = intake.getTransfer2Current();
            double fw = shooter.getFlywheelCurrent();
            telemetry.addData("Amps frontLeft", fl);
            telemetry.addData("Amps frontRight", fr);
            telemetry.addData("Amps backLeft", bl);
            telemetry.addData("Amps backRight", br);
            telemetry.addData("Amps intake", in);
            telemetry.addData("Amps transfer1", t1);
            telemetry.addData("Amps transfer2", t2);
            telemetry.addData("Amps shooter", fw);
            telemetry.addData("Amps TOTAL", fl + fr + bl + br + in + t1 + t2 + fw);
        }

        // Flywheel tuning constants (FlywheelPIDF + Constants)
        telemetry.addData("kP", FlywheelPIDF.kP);
        telemetry.addData("kI", FlywheelPIDF.kI);
        telemetry.addData("kD", FlywheelPIDF.kD);
        telemetry.addData("kS", FlywheelPIDF.kS);
        telemetry.addData("kV", FlywheelPIDF.kV);
        telemetry.addData("kA", FlywheelPIDF.kA);
        telemetry.addData("Ticks per rev", FlywheelPIDF.TICKS_PER_REV);
        telemetry.addData("Nominal voltage", Constants.NOMINAL_VOLTAGE);
        telemetry.addData("RPM tolerance", Constants.RPM_TOLERANCE);
        telemetry.addData("Ready hold (s)", Constants.READY_HOLD_SEC);
        telemetry.addData("Bang-bang on", Constants.USE_BANG_BANG);
        telemetry.addData("Bang-bang enter (RPM below)", Constants.BANG_BANG_ENTER_RPM);
        telemetry.addData("Bang-bang exit (RPM below)", Constants.BANG_BANG_EXIT_RPM);
        telemetry.addData("Shooter ready", flywheelOn && shooter.isReady());
        telemetry.addData("Ball block", blockOpen
                ? "OPEN (" + Constants.BALL_BLOCK_OPEN + ")"
                : "CLOSED (" + Constants.BALL_BLOCK_CLOSED + ")");
        telemetry.addData("Wheels FL/FR/BL/BR", "%.2f / %.2f / %.2f / %.2f",
                drivetrain.getFrontLeftPower(), drivetrain.getFrontRightPower(),
                drivetrain.getBackLeftPower(), drivetrain.getBackRightPower());
        telemetry.addLine("LS=drive/strafe  RS X=turn  RB=slow  LT=intake  LB=transfer  RT=flywheel  Dpad U/D=RPM  Dpad L=reset RPM  Y=flywheel on/off  X=ALL OFF toggle | D2: A=block open+idle off  B=block closed+idle on  LT=intake  LB=transfer  Y=intake+transfer  RT=intake REV  RB=transfer REV");
        telemetry.update();

    }
}
