package org.firstinspires.ftc.teamcode.firstcomp;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.FlywheelPIDF;
import org.firstinspires.ftc.teamcode.subsystems.CsvLogger;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;

/**
 * Flywheel step test: measures kA (for the model-based Kalman filter, RPM_SOURCE = 2)
 * and the reading noise R.
 *
 * Model: kA * dRPM/dt = u - kS - kV * RPM, so a step from a stop rises like
 * 1 - e^(-t / tau) with tau = kA / kV, i.e. kA = kV * tau.
 *
 * tau is found two ways (they should roughly agree):
 *   - "63%":        time to reach 63.2% of the final RPM (needs the run to fully settle)
 *   - "regression": fit of acceleration vs speed over the whole run (slope = -1/tau),
 *                   doesn't need a final RPM, so it's the one used for kA
 * R = variance of the hub's RPM reading over the last FINAL_SEC (steady speed, trend removed).
 *
 * How to use:
 *   1. Full battery, NO BALLS, hands clear. INIT moves nothing.
 *   2. START: waits for the flywheel to be stopped, then runs STEP_POWER for RUN_SEC.
 *   3. Read the results. A = run another trial (3 recommended), B = stop the flywheel now.
 *   4. Copy the AVERAGE kA into Constants.FLYWHEEL_MODEL_KA and R into Constants.MODEL_KF_R.
 * Every sample is also saved to /sdcard/FIRST/data/flystep_NNN.csv.
 */
@Config
@TeleOp(name = "Flywheel Step Test", group = "Test")
public class FlywheelStepTest extends LinearOpMode {

    public static double STEP_POWER   = 1.0;  // power for the step (0-1)
    public static double RUN_SEC      = 15.0; // long enough to level off (0 -> 2200 took ~5 s with bang-bang)
    public static double FINAL_SEC    = 1.0;  // final RPM and R come from the last this-many seconds
    public static double STOPPED_RPM  = 20;   // flywheel counts as stopped below this
    public static double BIN_SEC      = 0.1;  // speed bins for the regression

    private DcMotorEx motor;
    private VoltageSensor battery;
    private CsvLogger csv;
    private final List<Double> kAResults = new ArrayList<>();

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // Same motor setup as Shooter, so RPM readings match.
        motor = hardwareMap.get(DcMotorEx.class, Constants.FLYWHEEL_NAME);
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(Constants.FLYWHEEL_DIRECTION);
        battery = hardwareMap.voltageSensor.iterator().next();

        telemetry.addLine("Flywheel step test (kA + R). NO BALLS, hands clear.");
        telemetry.addLine("START = run a trial. B = stop the flywheel at any time.");
        telemetry.addData("Battery (V)", battery.getVoltage());
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        csv = new CsvLogger("flystep", "trial,time_s,raw_rpm,position_ticks,battery_v");

        int trial = 0;
        String result = "";
        boolean runNext = true;
        boolean prevA = false;
        while (opModeIsActive()) {
            if (runNext) {
                runNext = false;
                trial++;
                result = runTrial(trial);
            }
            boolean a = gamepad1.a;
            if (a && !prevA) runNext = true;
            prevA = a;

            telemetry.addData("Trial", trial);
            telemetry.addLine(result);
            if (!kAResults.isEmpty()) {
                double sum = 0;
                for (double k : kAResults) sum += k;
                telemetry.addData("AVERAGE kA (" + kAResults.size() + " trials)", "%.8f", sum / kAResults.size());
            }
            telemetry.addData("CSV", csv.getPath());
            telemetry.addLine("A = run another trial (3 recommended). Copy AVERAGE kA -> Constants.FLYWHEEL_MODEL_KA");
            telemetry.update();
            idle();
        }
        motor.setPower(0);
        csv.close();
    }

    private double readRpm() {
        return Constants.FLYWHEEL_ENCODER_SIGN * motor.getVelocity() / FlywheelPIDF.TICKS_PER_REV * 60.0;
    }

    /** Runs one step and returns a results text block. */
    private String runTrial(int trial) {
        motor.setPower(0);
        // Wait for the flywheel to stop (it coasts for a while).
        while (opModeIsActive() && Math.abs(readRpm()) > STOPPED_RPM) {
            if (gamepad1.b) return "Stopped (B) while waiting.";
            telemetry.addData("Trial " + trial, "waiting for flywheel to stop: %.0f RPM", readRpm());
            telemetry.update();
        }
        if (!opModeIsActive()) return "";

        List<double[]> samples = new ArrayList<>(); // {t, hubRpm, positionTicks}
        double voltSum = 0;
        int voltN = 0;
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime telemTimer = new ElapsedTime();
        motor.setPower(STEP_POWER);
        timer.reset();
        boolean aborted = false;
        while (opModeIsActive() && timer.seconds() < RUN_SEC) {
            if (gamepad1.b) { aborted = true; break; }
            double t = timer.seconds();
            double rpm = readRpm();
            double pos = Constants.FLYWHEEL_ENCODER_SIGN * motor.getCurrentPosition();
            samples.add(new double[]{t, rpm, pos});
            if (voltN < 1000 && (samples.size() % 10 == 0)) { // battery read is a separate hub command
                double v = battery.getVoltage();
                voltSum += v;
                voltN++;
                csv.log(trial, String.format(java.util.Locale.US, "%.4f", t), Math.round(rpm), (long) pos,
                        String.format(java.util.Locale.US, "%.2f", v));
            } else {
                csv.log(trial, String.format(java.util.Locale.US, "%.4f", t), Math.round(rpm), (long) pos, "");
            }
            if (telemTimer.milliseconds() > 200) {
                telemTimer.reset();
                telemetry.addData("Trial " + trial, "running %.1f / %.0f s", t, RUN_SEC);
                telemetry.addData("RPM", "%.0f", rpm);
                telemetry.update();
            }
        }
        motor.setPower(0);
        if (aborted || !opModeIsActive()) return "Trial " + trial + " stopped early, not counted.";

        double avgVolt = voltN > 0 ? voltSum / voltN : Constants.NOMINAL_VOLTAGE;
        double uNominal = STEP_POWER * avgVolt / Constants.NOMINAL_VOLTAGE;
        double kV = FlywheelPIDF.kV, kS = FlywheelPIDF.kS;
        double tEnd = samples.get(samples.size() - 1)[0];

        // Final RPM and R from the last FINAL_SEC: linear fit, R = variance around it.
        List<double[]> tail = new ArrayList<>();
        for (double[] s : samples) if (s[0] >= tEnd - FINAL_SEC) tail.add(new double[]{s[0], s[1]});
        double[] line = fitLine(tail); // {intercept, slope}
        double finalRpm = line[0] + line[1] * tEnd;
        double r = 0;
        for (double[] p : tail) { double e = p[1] - (line[0] + line[1] * p[0]); r += e * e; }
        r /= Math.max(1, tail.size() - 2);
        double slopePctPerSec = finalRpm != 0 ? 100 * line[1] / finalRpm : 0;

        // tau from 63.2% crossing (3 samples in a row above, to skip noise).
        double tau63 = Double.NaN;
        int above = 0;
        for (double[] s : samples) {
            above = s[1] >= 0.632 * finalRpm ? above + 1 : 0;
            if (above == 3) { tau63 = s[0]; break; }
        }

        // tau from regression: bin speed from position change, then accel vs speed.
        List<double[]> bins = new ArrayList<>(); // {t mid, rpm}
        int start = 0;
        for (int i = 1; i < samples.size(); i++) {
            if (samples.get(i)[0] - samples.get(start)[0] >= BIN_SEC) {
                double dt = samples.get(i)[0] - samples.get(start)[0];
                double rpm = (samples.get(i)[2] - samples.get(start)[2]) / FlywheelPIDF.TICKS_PER_REV / dt * 60.0;
                bins.add(new double[]{(samples.get(i)[0] + samples.get(start)[0]) / 2, rpm});
                start = i;
            }
        }
        List<double[]> accelVsSpeed = new ArrayList<>(); // {rpm, rpm/s}
        for (int i = 1; i + 1 < bins.size(); i++) {
            double acc = (bins.get(i + 1)[1] - bins.get(i - 1)[1]) / (bins.get(i + 1)[0] - bins.get(i - 1)[0]);
            accelVsSpeed.add(new double[]{bins.get(i)[1], acc});
        }
        double[] reg = fitLine(accelVsSpeed);
        double tauReg = reg[1] < 0 ? -1.0 / reg[1] : Double.NaN;
        double kA = kV * tauReg;
        if (!Double.isNaN(kA) && kA > 0) kAResults.add(kA);

        double modelFinal = (uNominal - kS) / kV;
        return String.format(java.util.Locale.US,
                "Trial %d done (battery %.2f V, u at nominal %.3f)\n"
                        + "tau (regression) = %.3f s  -> kA = %.8f\n"
                        + "tau (63%%)        = %.3f s  (should be close)\n"
                        + "final RPM %.0f, model kS/kV predicts %.0f\n"
                        + "end slope %.2f %%/s %s\n"
                        + "R (reading variance) = %.0f RPM^2 (std %.1f RPM) -> Constants.MODEL_KF_R",
                trial, avgVolt, uNominal, tauReg, kA, tau63, finalRpm, modelFinal,
                slopePctPerSec, Math.abs(slopePctPerSec) > 1 ? "(NOT settled: raise RUN_SEC, 63% value is off)" : "(settled)",
                r, Math.sqrt(r));
    }

    /** Least-squares line through {x, y} points. Returns {intercept, slope}. */
    private static double[] fitLine(List<double[]> pts) {
        int n = pts.size();
        if (n < 2) return new double[]{n == 1 ? pts.get(0)[1] : 0, 0};
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double[] p : pts) { sx += p[0]; sy += p[1]; sxx += p[0] * p[0]; sxy += p[0] * p[1]; }
        double denom = n * sxx - sx * sx;
        if (denom == 0) return new double[]{sy / n, 0};
        double slope = (n * sxy - sx * sy) / denom;
        return new double[]{(sy - slope * sx) / n, slope};
    }
}
