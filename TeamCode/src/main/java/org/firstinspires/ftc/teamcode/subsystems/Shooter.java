package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.FlywheelPIDF;

/**
 * Outtake flywheel ("shooter") plus the ball block servo in front of it.
 *
 * The flywheel uses the team's FlywheelPIDF controller (PID + kS/kV/kA feedforward,
 * gains tunable in FTC Dashboard). On top of that, the power is scaled by
 * NOMINAL_VOLTAGE / battery voltage so a low battery still reaches the same RPM.
 *
 * Call update() once every loop. Nothing moves until you call a method:
 * creating a Shooter does not spin the motor or move the servo.
 */
public class Shooter {

    private final FlywheelPIDF flywheel;
    private final Servo ballBlock;
    private final VoltageSensor battery;

    // Times how long the flywheel has been continuously at speed.
    private final ElapsedTime atSpeedTimer = new ElapsedTime();
    private boolean wasAtSpeed = false;

    private double targetRpm = 0;
    private double currentRpm = 0; // RPM used for control (filtered if USE_KALMAN is on)
    private double rawRpm = 0;     // RPM straight from the encoder
    private final KalmanFilter1D rpmFilter = new KalmanFilter1D();
    private final PositionWindowRpm posWindow = new PositionWindowRpm();      // RPM_SOURCE 1
    private final FlywheelModelFilter modelFilter = new FlywheelModelFilter(); // RPM_SOURCE 2
    private int rpmSource = 0;          // source actually used this loop (2 falls back to 0 without kA)
    private int shotBoostLoops = 0;     // loops left with the model filter's Q raised (ball hit)
    private double lastPowerNominal = 0; // power sent last loop, at NOMINAL_VOLTAGE (model filter input)
    private double fastRpm = 0;         // RPM for bang-bang and dipDetected (hub reading in sources 1/2)
    private boolean wasSpinning = false;
    private double power = 0;
    private double batteryVolts = 12.0; // read once per update()
    private String mode = "OFF"; // OFF, BANG-BANG or PIDF
    private boolean bangActive = false; // remembered between loops for the enter/exit thresholds
    private boolean feedforwardOnly = false; // true: kS + kV * RPM only, no PID, no bang-bang

    // Shot meter state (see measureShot)
    private final ElapsedTime shotTimer = new ElapsedTime();
    private int shotPhase = 0; // 0 waiting, 1 recovering, 2 watching overshoot
    private double shotLowest = 0, shotRecoverSec = 0, shotOvershoot = 0;
    private double lastLowestRpm = 0, lastRecoverSec = 0, lastOvershootRpm = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double shotBangSec = 0, lastBangSec = 0; // time spent at full power during a shot
    private int bangTriggers = 0;                    // times bang-bang switched on since START
    private int shotsMeasured = 0;

    // CSV log of the flywheel (see Constants.LOG_SHOOTER_CSV). Opened on the first update().
    private CsvLogger csv = null;
    private final ElapsedTime csvTimer = new ElapsedTime();
    private final ElapsedTime csvLoopTimer = new ElapsedTime();
    private boolean feeding = false; // logging only: is the transfer pushing balls in?

    public Shooter(HardwareMap hardwareMap) {
        // Same motor setup as TeleOpTest, so RPM readings match.
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, Constants.FLYWHEEL_NAME);
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motor.setDirection(Constants.FLYWHEEL_DIRECTION);
        flywheel = new FlywheelPIDF(hardwareMap, motor);

        ballBlock = hardwareMap.get(Servo.class, Constants.BALL_BLOCK_NAME);
        battery = hardwareMap.voltageSensor.iterator().next();
    }

    /** Target flywheel speed. 0 turns the flywheel off. */
    public void setTargetRpm(double rpm) {
        targetRpm = rpm;
    }

    public void stop() {
        setTargetRpm(0);
    }

    /**
     * true: power = (kS + kV * target RPM) * voltage scale, with no PID feedback
     * and no bang-bang. Default false (normal PIDF + bang-bang).
     */
    public void setFeedforwardOnly(boolean on) {
        feedforwardOnly = on;
    }

    /** Run the velocity controller. Call once per loop. */
    public void update() {
        rawRpm = flywheel.getRPM();
        batteryVolts = battery.getVoltage(); // one hub read per loop, reused below
        boolean starting = targetRpm > 0 && !wasSpinning;

        int source = Constants.RPM_SOURCE;
        if (source == 2 && Constants.FLYWHEEL_MODEL_KA <= 0) source = 0; // no kA measured yet
        if (source != 1 && source != 2) source = 0;

        // Position window always runs (bulk-cached read) so it has history when switched on.
        double windowRpm = posWindow.update(
                Constants.FLYWHEEL_ENCODER_SIGN * flywheel.getEncoderPosition(),
                FlywheelPIDF.TICKS_PER_REV, Constants.POS_WINDOW_SEC, rawRpm);

        if (source == 2) {
            if (starting || rpmSource != 2) {
                modelFilter.reset(rawRpm, Constants.MODEL_KF_R);
            }
            // A ball slows the wheel in a way the model can't predict: trust the reading
            // more while feeding and for a few loops after a big jump.
            boolean boost = feeding || shotBoostLoops > 0;
            double q = Constants.MODEL_KF_Q * (boost ? Constants.MODEL_KF_SHOT_Q_MULT : 1);
            currentRpm = modelFilter.update(rawRpm, lastPowerNominal,
                    FlywheelPIDF.kS, FlywheelPIDF.kV, Constants.FLYWHEEL_MODEL_KA,
                    q, Constants.MODEL_KF_R);
            if (Math.abs(modelFilter.getInnovation()) > Constants.MODEL_KF_JUMP_RPM) {
                shotBoostLoops = 3;
            } else if (shotBoostLoops > 0) {
                shotBoostLoops--;
            }
        } else if (source == 1) {
            currentRpm = windowRpm;
        } else if (Constants.USE_KALMAN) {
            // Start the filter at the real reading when the flywheel turns on, so it doesn't lag from 0.
            if (starting) {
                rpmFilter.reset(rawRpm);
            }
            currentRpm = rpmFilter.update(rawRpm, Constants.KALMAN_Q, Constants.KALMAN_R);
        } else {
            currentRpm = rawRpm;
        }
        if (source != 0 || !Constants.USE_KALMAN) {
            rpmFilter.reset(rawRpm); // keep it ready to switch on without a jump
        }
        rpmSource = source;
        // Sources 1/2: bang-bang and dip detection use the fast hub reading (no delay on shots).
        fastRpm = source == 0 ? currentRpm : rawRpm;
        wasSpinning = targetRpm > 0;

        if (targetRpm <= 0) {
            power = 0;
            mode = "OFF";
            bangActive = false;
        } else {
            // Always run the PIDF so its timer and error history stay current.
            double voltageScale = Constants.NOMINAL_VOLTAGE / Math.max(batteryVolts, 1.0);
            double pidfPower = flywheel.controller(targetRpm, currentRpm) * voltageScale;

            // Two thresholds: turn on below ENTER, turn off once within EXIT.
            double error = targetRpm - fastRpm;
            if (!Constants.USE_BANG_BANG || Constants.SHOOTER_OPEN_LOOP || feedforwardOnly) {
                bangActive = false;
            } else if (error > Constants.BANG_BANG_ENTER_RPM) {
                bangActive = true;
            } else if (error < Constants.BANG_BANG_EXIT_RPM) {
                bangActive = false;
            }

            if (bangActive && !"BANG-BANG".equals(mode)) {
                bangTriggers++;
            }

            if (feedforwardOnly) {
                // No feedback: measured feedforward only, scaled for battery voltage.
                bangActive = false;
                power = (FlywheelPIDF.kS + FlywheelPIDF.kV * targetRpm) * voltageScale;
                mode = "FEEDFORWARD";
            } else if (Constants.SHOOTER_OPEN_LOOP) {
                // Fixed power, no feedback (for comparing with PIDF).
                bangActive = false;
                power = Constants.OPEN_LOOP_POWER;
                mode = "OPEN-LOOP";
            } else if (bangActive) {
                // Far below target: full power to spin up / recover after a shot.
                power = 1.0;
                mode = "BANG-BANG";
            } else {
                // Close to target: PIDF holds the speed smoothly.
                power = pidfPower;
                mode = "PIDF";
            }
            power = Math.max(0, Math.min(1, power));
        }
        flywheel.setPower(power);
        lastPowerNominal = power * batteryVolts / Constants.NOMINAL_VOLTAGE; // model filter input next loop

        // Restart the "at speed" timer whenever the flywheel falls out of tolerance.
        boolean atSpeed = isAtSpeed();
        if (atSpeed && !wasAtSpeed) {
            atSpeedTimer.reset();
        }
        wasAtSpeed = atSpeed;

        measureShot();
        logCsv();
    }

    /** One CSV row per loop while Constants.LOG_SHOOTER_CSV is on. */
    private void logCsv() {
        if (!Constants.LOG_SHOOTER_CSV) return;
        if (csv == null) {
            csv = new CsvLogger("shooter",
                    "time_s,loop_ms,target_rpm,current_rpm,raw_rpm,power,mode,feeding,flywheel_amps,battery_v,rpm_source");
            csvTimer.reset();
            csvLoopTimer.reset();
        }
        double loopMs = csvLoopTimer.milliseconds();
        csvLoopTimer.reset();
        csv.log(String.format(java.util.Locale.US, "%.3f", csvTimer.seconds()),
                String.format(java.util.Locale.US, "%.1f", loopMs),
                Math.round(targetRpm), Math.round(currentRpm), Math.round(rawRpm),
                String.format(java.util.Locale.US, "%.3f", power), mode,
                feeding ? 1 : 0,
                String.format(java.util.Locale.US, "%.2f", flywheel.getCurrent()),
                String.format(java.util.Locale.US, "%.2f", batteryVolts),
                rpmSource);
    }

    /** For the CSV log only: tell the shooter whether the transfer is feeding balls right now. */
    public void setFeeding(boolean feeding) {
        this.feeding = feeding;
    }

    /** Save and close the CSV file. Call once when the OpMode ends. */
    public void closeLog() {
        if (csv != null) csv.close();
    }

    /** Where the CSV is being written, or "off". */
    public String getLogPath() { return csv == null ? "off" : csv.getPath(); }
    public int getLogRows() { return csv == null ? 0 : csv.getRows(); }

    /**
     * Shot meter (telemetry only, doesn't change control). A "shot" starts when the RPM
     * drops more than SHOT_METER_DIP_RPM below target. It records the lowest RPM, the time
     * to get back within SHOT_METER_BACK_RPM of target, and the overshoot in the
     * SHOT_METER_WATCH_SEC after that.
     */
    private void measureShot() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (bangActive) shotBangSec += dt;

        if (targetRpm <= 0) {
            shotPhase = 0;
            return;
        }
        double error = targetRpm - currentRpm;
        switch (shotPhase) {
            case 0: // waiting for a dip
                if (error > Constants.SHOT_METER_DIP_RPM) {
                    shotPhase = 1;
                    shotTimer.reset();
                    shotLowest = currentRpm;
                    shotOvershoot = 0;
                    shotBangSec = 0;
                }
                break;
            case 1: // recovering
                shotLowest = Math.min(shotLowest, currentRpm);
                if (error <= Constants.SHOT_METER_BACK_RPM) {
                    shotRecoverSec = shotTimer.seconds();
                    shotPhase = 2;
                    shotTimer.reset();
                }
                break;
            case 2: // watching for overshoot
                shotOvershoot = Math.max(shotOvershoot, currentRpm - targetRpm);
                if (shotTimer.seconds() >= Constants.SHOT_METER_WATCH_SEC) {
                    lastLowestRpm = shotLowest;
                    lastRecoverSec = shotRecoverSec;
                    lastOvershootRpm = shotOvershoot;
                    lastBangSec = shotBangSec;
                    shotsMeasured++;
                    shotPhase = 0;
                }
                break;
        }
    }

    /** RPM is within RPM_TOLERANCE of the target right now. */
    public boolean isAtSpeed() {
        return targetRpm > 0 && Math.abs(targetRpm - currentRpm) <= Constants.RPM_TOLERANCE;
    }

    /** At speed and has stayed there for READY_HOLD_SEC. Safe to feed a ball. */
    public boolean isReady() {
        return wasAtSpeed && atSpeedTimer.seconds() >= Constants.READY_HOLD_SEC;
    }

    /** RPM has dropped far enough below target that a ball just went through. */
    public boolean dipDetected() {
        return targetRpm > 0 && fastRpm < targetRpm - Constants.SHOT_DIP_RPM;
    }

    public void openBallBlock() {
        ballBlock.setPosition(Constants.BALL_BLOCK_OPEN);
    }

    public void closeBallBlock() {
        ballBlock.setPosition(Constants.BALL_BLOCK_CLOSED);
    }

    public double getTargetRpm() { return targetRpm; }
    public double getCurrentRpm() { return currentRpm; }
    /** RPM straight from the encoder, before the Kalman filter. */
    public double getRawRpm() { return rawRpm; }
    /** Kalman gain K (0-1): how much each new reading counts. 0 when the filter is off. */
    public double getKalmanGain() { return Constants.USE_KALMAN ? rpmFilter.getGain() : 0; }
    public double getPower() { return power; }
    /** RPM source used this loop: "0 hub", "1 window", "2 model" (2 shows as 0 until FLYWHEEL_MODEL_KA is set). */
    public String getRpmSourceName() {
        String name = rpmSource == 2 ? "2 model" : rpmSource == 1 ? "1 window" : "0 hub";
        if (Constants.RPM_SOURCE == 2 && rpmSource != 2) name += " (set FLYWHEEL_MODEL_KA!)";
        return name;
    }
    /** Model filter gain K (0-1) when RPM_SOURCE = 2, else 0. */
    public double getModelGain() { return rpmSource == 2 ? modelFilter.getGain() : 0; }
    /** Which controller ran this loop: OFF, BANG-BANG or PIDF. */
    public String getMode() { return mode; }
    /** Last measured shot: lowest RPM after the dip. */
    public double getLastLowestRpm() { return lastLowestRpm; }
    /** Last measured shot: seconds from the dip until back near target. */
    public double getLastRecoverSec() { return lastRecoverSec; }
    /** Last measured shot: how far above target it went after recovering (0 = none). */
    public double getLastOvershootRpm() { return lastOvershootRpm; }
    public int getShotsMeasured() { return shotsMeasured; }
    /** Last measured shot: seconds spent at full power (bang-bang). 0 = bang-bang never ran. */
    public double getLastBangSec() { return lastBangSec; }
    /** How many times bang-bang has switched on since START. */
    public int getBangTriggers() { return bangTriggers; }
    public double getEncoderTicksPerSec() { return flywheel.getTicksPerSecond(); }
    public int getEncoderPosition() { return flywheel.getEncoderPosition(); }
    /** Battery voltage read in the last update(). */
    public double getBatteryVoltage() { return batteryVolts; }
    public double getFlywheelCurrent() { return flywheel.getCurrent(); }
}
