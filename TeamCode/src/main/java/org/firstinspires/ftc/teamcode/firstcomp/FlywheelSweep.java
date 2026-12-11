package org.firstinspires.ftc.teamcode.firstcomp;
import org.firstinspires.ftc.teamcode.Constants;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.CsvLogger;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.Locale;

/**
 * Unloaded flywheel speed sweep: a repeatable score for the flywheel tuning.
 * (Same idea as a Worlds team's "Flywheel Test", adapted to our single motor.)
 *
 * Runs the real Shooter controller (PIDF + bang-bang + voltage scaling, whatever
 * Constants/FlywheelPIDF are set to) at each speed in TARGET_RPMS:
 *   - STAGE_SEC at the target, measuring only after MEASURE_START_SEC (settled)
 *   - REST_SEC coasting at 0 between targets
 * For each stage it reports:
 *   - spin-up time: from the stage start until first within RPM_TOLERANCE
 *   - mean error and worst error while measuring (RPM, + = below target)
 *   - mean power while measuring: near 1.0 = no headroom left to recover after a shot
 *
 * Run it before and after changing a gain to see if the change helped.
 * Every loop is also saved to /sdcard/FIRST/data/sweep_<date-time>.csv.
 *
 * How to use: NO BALLS, hands clear. INIT moves nothing. The sweep starts at START.
 * B (or STOP) ends the sweep at any time. About 50 s for all stages.
 */
@Config
@TeleOp(name = "Flywheel Sweep", group = "Test")
public class FlywheelSweep extends LinearOpMode {

    public static double STAGE_SEC         = 6.0;  // time at each target
    public static double MEASURE_START_SEC = 3.0;  // ignore spin-up before this
    public static double REST_SEC          = 2.0;  // coast at 0 between targets
    public static double NO_SPEED_FAULT_SEC = 0.75; // stop if still no speed after this
    public static double FROM_REST_STAGE_SEC = 12.0; // stage 1 (from rest to the shot RPM) gets longer

    // Stage 1 is the auto/TeleOp shot RPM from rest: its spin-up time is what SPIN_UP_TIMEOUT needs.
    // The rest show steady error and power headroom (2700/2900 show how little is left).
    private static final double[] TARGET_RPMS = {Constants.START_SHOT_RPM, 1500, 2000, 2300, 2500, 2700, 2900};

    private static final String CSV_HEADER =
            "run_s,loop_ms,stage,stage_s,measuring,target_rpm,rpm,error_rpm,power,mode,battery_v";

    private Shooter shooter;
    private CsvLogger log;
    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();
    private String fault = null;

    private static final class StageResult {
        double spinUpSec = -1; // -1 = never reached the target
        int samples;
        double sumError, maxAbsError, sumPower;
    }

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(Constants.TELEMETRY_INTERVAL_MS);
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        shooter = new Shooter(hardwareMap); // does not move anything

        telemetry.addLine("Unloaded flywheel sweep. NO BALLS, hands clear.");
        telemetry.addLine("Sweep starts at START. B or STOP ends it.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        log = new CsvLogger("sweep", CSV_HEADER);
        StageResult[] results = new StageResult[TARGET_RPMS.length];
        int done = 0;
        runTimer.reset();
        loopTimer.reset();
        try {
            for (int stage = 0; stage < TARGET_RPMS.length && canRun(); stage++) {
                StageResult r = runStage(stage);
                if (r == null) break;
                results[done++] = r;
                if (done < TARGET_RPMS.length) coast(stage);
            }
        } finally {
            shooter.stop();
            shooter.update();
            shooter.closeLog();
            log.close();
        }

        // Results stay on screen until STOP.
        while (opModeIsActive()) {
            telemetry.addData("Sweep", done == TARGET_RPMS.length ? "Complete" : "Stopped early");
            if (fault != null) telemetry.addData("FAULT", fault);
            telemetry.addData("CSV", log.getPath());
            telemetry.addLine("target: spin-up | mean err / worst err | mean power   (1st line = from rest)");
            for (int i = 0; i < done; i++) {
                StageResult r = results[i];
                telemetry.addLine(String.format(Locale.US, "%4.0f: %s | %+.0f / %.0f RPM | %.2f",
                        TARGET_RPMS[i],
                        r.spinUpSec < 0 ? "never" : String.format(Locale.US, "%.2f s", r.spinUpSec),
                        r.samples > 0 ? r.sumError / r.samples : 0,
                        r.maxAbsError,
                        r.samples > 0 ? r.sumPower / r.samples : 0));
            }
            telemetry.addLine("+ error = below target. Mean power near 1.0 = no headroom for shots.");
            telemetry.update();
            idle();
        }
    }

    private StageResult runStage(int stage) {
        double target = TARGET_RPMS[stage];
        StageResult r = new StageResult();
        ElapsedTime stageTimer = new ElapsedTime();
        shooter.setTargetRpm(target);

        double stageSec = stage == 0 ? FROM_REST_STAGE_SEC : STAGE_SEC;
        while (canRun() && stageTimer.seconds() < stageSec) {
            shooter.update();
            double t = stageTimer.seconds();
            double rpm = shooter.getCurrentRpm();
            double error = target - rpm;
            // Measure the same-length window at the end of every stage (the from-rest stage is longer)
            boolean measuring = t >= stageSec - (STAGE_SEC - MEASURE_START_SEC);

            if (t >= NO_SPEED_FAULT_SEC && rpm <= 0) {
                fault = "No positive flywheel speed. Check motor direction / encoder.";
                return null;
            }
            if (r.spinUpSec < 0 && Math.abs(error) <= Constants.RPM_TOLERANCE) {
                r.spinUpSec = t;
            }
            if (measuring) {
                r.samples++;
                r.sumError += error;
                r.maxAbsError = Math.max(r.maxAbsError, Math.abs(error));
                r.sumPower += shooter.getPower();
            }

            logRow(stage + 1, t, measuring, target, rpm, error);
            if (telemetryTimer.milliseconds() >= Constants.TELEMETRY_INTERVAL_MS) {
                telemetryTimer.reset();
                telemetry.addData("Stage", "%d / %d", stage + 1, TARGET_RPMS.length);
                telemetry.addData("Phase", measuring ? "Measuring" : "Settling");
                telemetry.addData("Target RPM", target);
                telemetry.addData("Current RPM", rpm);
                telemetry.addData("Error RPM", error);
                telemetry.addData("Power", shooter.getPower());
                telemetry.addData("Mode", shooter.getMode());
                telemetry.addData("Battery (V)", shooter.getBatteryVoltage());
                telemetry.update();
            }
        }
        return canRun() ? r : null;
    }

    private void coast(int stage) {
        shooter.stop();
        ElapsedTime rest = new ElapsedTime();
        while (canRun() && rest.seconds() < REST_SEC) {
            shooter.update();
            logRow(stage + 1, -rest.seconds(), false, 0, shooter.getCurrentRpm(), 0);
            if (telemetryTimer.milliseconds() >= Constants.TELEMETRY_INTERVAL_MS) {
                telemetryTimer.reset();
                telemetry.addData("Status", "Coasting between targets");
                telemetry.addData("Current RPM", shooter.getCurrentRpm());
                telemetry.update();
            }
        }
    }

    /** stage_s is negative while coasting after that stage. */
    private void logRow(int stage, double stageSec, boolean measuring, double target,
                        double rpm, double error) {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        log.log(String.format(Locale.US, "%.3f", runTimer.seconds()),
                String.format(Locale.US, "%.1f", loopMs),
                stage,
                String.format(Locale.US, "%.3f", stageSec),
                measuring ? 1 : 0,
                Math.round(target), Math.round(rpm), Math.round(error),
                String.format(Locale.US, "%.3f", shooter.getPower()),
                shooter.getMode(),
                String.format(Locale.US, "%.2f", shooter.getBatteryVoltage()));
    }

    private boolean canRun() {
        return opModeIsActive() && !gamepad1.b;
    }
}
