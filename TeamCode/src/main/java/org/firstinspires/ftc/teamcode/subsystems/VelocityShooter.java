package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.FlywheelPIDF;

/**
 * Flywheel using the Control Hub's built-in velocity control (setVelocity) instead of
 * our own PIDF + setPower (Shooter). Same ball block servo and the same public methods
 * Final TeleOp uses, so Final TeleOp Velocity can swap it in.
 *
 * The hub runs its own PIDF loop on the motor. We only send:
 *   - the target speed (setVelocity, ticks per second)
 *   - the gains (setVelocityPIDFCoefficients). P, I, D come from Dashboard (VelocityShooter).
 *     F is worked out from our measured kS and kV (FlywheelPIDF) for the current target
 *     and battery voltage, so the hub starts from the right power and P/I only fix the rest.
 *     F is re-sent only when it changes by more than F_RESEND_FRACTION (each send is a hub command).
 *
 * SAFETY:
 *   - LOCKED until Constants.FLYWHEEL_WIRES_SWAPPED is true. With the encoder counting backward,
 *     the hub loop would push to full power. Locked = flywheel never spins.
 *   - FAULT (latched until the OpMode restarts, flywheel cut to 0) if:
 *       RPM goes below -BACKWARD_TRIP_RPM while the target is forward (wires/flag wrong), or
 *       RPM stays under STALL_RPM for STALL_TRIP_SEC with a target set (encoder unplugged or jammed).
 *   - Target 0 switches to plain power 0 so the flywheel coasts. (In velocity mode, 0 would
 *     make the hub brake it hard.)
 *
 * Nothing moves when it's created (G403). Call update() once per loop.
 */
@Config
public class VelocityShooter {

    // Hub velocity PIDF gains. TODO tune: starting points only (P = ~0.1 x F, I = ~0.1 x P).
    public static double VEL_P = 2.5;
    public static double VEL_I = 0.25;
    public static double VEL_D = 0;
    // 0 = work F out from kS/kV/battery (recommended). Anything else = use this F always.
    public static double VEL_F_OVERRIDE = 0;
    public static double F_RESEND_FRACTION = 0.02; // resend F when it changes more than 2%

    // Safety trips
    public static double BACKWARD_TRIP_RPM = 150; // RPM this far below 0 with a forward target = fault
    public static double STALL_RPM = 100;          // "not moving"
    public static double STALL_TRIP_SEC = 2.0;     // not moving this long with a target = fault

    private static final double HUB_FULL_POWER = 32767; // hub's internal units for power 1.0

    private final DcMotorEx motor;
    private final Servo ballBlock;
    private final VoltageSensor battery;

    private double targetRpm = 0;
    private double currentRpm = 0;
    private double batteryVolts = 12.0;
    private boolean velocityMode = false; // motor currently in RUN_USING_ENCODER
    private boolean coasting = false;     // power 0 already written (each write is a hub command)
    private double lastF = Double.NaN, lastP = Double.NaN, lastI = Double.NaN, lastD = Double.NaN;
    private double lastSentTicks = Double.NaN;
    private String fault = null;

    private final ElapsedTime atSpeedTimer = new ElapsedTime();
    private boolean wasAtSpeed = false;
    private final ElapsedTime stallTimer = new ElapsedTime();
    private boolean stallTiming = false;

    // Shot meter (same idea as Shooter): dip depth, recovery time, overshoot.
    private final ElapsedTime shotTimer = new ElapsedTime();
    private int shotPhase = 0;
    private double shotLowest = 0, shotRecoverSec = 0, shotOvershoot = 0;
    private double lastLowestRpm = 0, lastRecoverSec = 0, lastOvershootRpm = 0;
    private int shotsMeasured = 0;

    // CSV log: /sdcard/FIRST/data/shooter_vel_NNN.csv (Constants.LOG_SHOOTER_CSV)
    private CsvLogger csv = null;
    private final ElapsedTime csvTimer = new ElapsedTime();
    private final ElapsedTime csvLoopTimer = new ElapsedTime();
    private boolean feeding = false;

    public VelocityShooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, Constants.FLYWHEEL_NAME);
        motor.setDirection(Constants.FLYWHEEL_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // coast until a target is set

        ballBlock = hardwareMap.get(Servo.class, Constants.BALL_BLOCK_NAME);
        battery = hardwareMap.voltageSensor.iterator().next();
    }

    /** Target flywheel speed. 0 = coast to a stop. */
    public void setTargetRpm(double rpm) {
        targetRpm = Math.max(0, rpm);
    }

    public void stop() {
        setTargetRpm(0);
    }

    public void update() {
        currentRpm = Constants.FLYWHEEL_ENCODER_SIGN * motor.getVelocity()
                / FlywheelPIDF.TICKS_PER_REV * 60.0;
        batteryVolts = battery.getVoltage();

        boolean run = targetRpm > 0 && isUnlocked() && fault == null;
        if (run) {
            checkSafety();
            run = fault == null;
        } else {
            stallTiming = false;
        }

        if (run) {
            if (!velocityMode) {
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                velocityMode = true;
                coasting = false;
                lastSentTicks = Double.NaN;
            }
            sendGainsIfChanged();
            double ticks = targetRpm * FlywheelPIDF.TICKS_PER_REV / 60.0;
            if (ticks != lastSentTicks) {
                motor.setVelocity(ticks);
                lastSentTicks = ticks;
            }
        } else {
            coast();
        }

        boolean atSpeed = isAtSpeed();
        if (atSpeed && !wasAtSpeed) atSpeedTimer.reset();
        wasAtSpeed = atSpeed;

        measureShot();
        logCsv();
    }

    private void coast() {
        if (velocityMode) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            velocityMode = false;
            coasting = false;
        }
        if (!coasting) {
            motor.setPower(0);
            coasting = true;
        }
    }

    private void checkSafety() {
        if (currentRpm < -BACKWARD_TRIP_RPM) {
            fault = "spinning BACKWARD (" + Math.round(currentRpm)
                    + " RPM): check wires and FLYWHEEL_WIRES_SWAPPED";
            return;
        }
        if (currentRpm < STALL_RPM) {
            if (!stallTiming) {
                stallTiming = true;
                stallTimer.reset();
            } else if (stallTimer.seconds() >= STALL_TRIP_SEC) {
                fault = "not turning after " + STALL_TRIP_SEC + " s: encoder unplugged or jammed?";
            }
        } else {
            stallTiming = false;
        }
    }

    /** F so that F x target = the power our kS/kV say is needed, at today's battery voltage. */
    private double computeF() {
        if (VEL_F_OVERRIDE > 0) return VEL_F_OVERRIDE;
        double ticks = targetRpm * FlywheelPIDF.TICKS_PER_REV / 60.0;
        double power = (FlywheelPIDF.kS + FlywheelPIDF.kV * targetRpm)
                * Constants.NOMINAL_VOLTAGE / Math.max(batteryVolts, 6.0);
        return HUB_FULL_POWER * Math.min(power, 1.0) / Math.max(ticks, 1.0);
    }

    private void sendGainsIfChanged() {
        double f = computeF();
        boolean fChanged = Double.isNaN(lastF) || Math.abs(f - lastF) > F_RESEND_FRACTION * lastF;
        boolean pidChanged = VEL_P != lastP || VEL_I != lastI || VEL_D != lastD;
        if (fChanged || pidChanged) {
            motor.setVelocityPIDFCoefficients(VEL_P, VEL_I, VEL_D, f);
            lastF = f;
            lastP = VEL_P;
            lastI = VEL_I;
            lastD = VEL_D;
        }
    }

    private void measureShot() {
        if (targetRpm <= 0 || !velocityMode) {
            shotPhase = 0;
            return;
        }
        double error = targetRpm - currentRpm;
        switch (shotPhase) {
            case 0:
                if (error > Constants.SHOT_METER_DIP_RPM) {
                    shotPhase = 1;
                    shotTimer.reset();
                    shotLowest = currentRpm;
                    shotOvershoot = 0;
                }
                break;
            case 1:
                shotLowest = Math.min(shotLowest, currentRpm);
                if (error <= Constants.SHOT_METER_BACK_RPM) {
                    shotRecoverSec = shotTimer.seconds();
                    shotPhase = 2;
                    shotTimer.reset();
                }
                break;
            case 2:
                shotOvershoot = Math.max(shotOvershoot, currentRpm - targetRpm);
                if (shotTimer.seconds() >= Constants.SHOT_METER_WATCH_SEC) {
                    lastLowestRpm = shotLowest;
                    lastRecoverSec = shotRecoverSec;
                    lastOvershootRpm = shotOvershoot;
                    shotsMeasured++;
                    shotPhase = 0;
                }
                break;
        }
    }

    private void logCsv() {
        if (!Constants.LOG_SHOOTER_CSV) return;
        if (csv == null) {
            csv = new CsvLogger("shooter_vel",
                    "time_s,loop_ms,target_rpm,current_rpm,hub_f,state,feeding,flywheel_amps,battery_v");
            csvTimer.reset();
            csvLoopTimer.reset();
        }
        double loopMs = csvLoopTimer.milliseconds();
        csvLoopTimer.reset();
        csv.log(String.format(java.util.Locale.US, "%.3f", csvTimer.seconds()),
                String.format(java.util.Locale.US, "%.1f", loopMs),
                Math.round(targetRpm), Math.round(currentRpm),
                String.format(java.util.Locale.US, "%.2f", Double.isNaN(lastF) ? 0 : lastF),
                getState(), feeding ? 1 : 0,
                String.format(java.util.Locale.US, "%.2f", getFlywheelCurrent()),
                String.format(java.util.Locale.US, "%.2f", batteryVolts));
    }

    public boolean isUnlocked() { return Constants.FLYWHEEL_WIRES_SWAPPED; }

    /** Latched fault message, or null if OK. */
    public String getFault() { return fault; }

    /** LOCKED, FAULT, OFF or VELOCITY. */
    public String getState() {
        if (!isUnlocked()) return "LOCKED";
        if (fault != null) return "FAULT";
        return velocityMode ? "VELOCITY" : "OFF";
    }

    public boolean isAtSpeed() {
        return velocityMode && targetRpm > 0
                && Math.abs(targetRpm - currentRpm) <= Constants.RPM_TOLERANCE;
    }

    public boolean isReady() {
        return wasAtSpeed && atSpeedTimer.seconds() >= Constants.READY_HOLD_SEC;
    }

    public void setFeeding(boolean feeding) { this.feeding = feeding; }
    public void closeLog() { if (csv != null) csv.close(); }
    public String getLogPath() { return csv == null ? "off" : csv.getPath(); }
    public int getLogRows() { return csv == null ? 0 : csv.getRows(); }

    public void openBallBlock() { ballBlock.setPosition(Constants.BALL_BLOCK_OPEN); }
    public void closeBallBlock() { ballBlock.setPosition(Constants.BALL_BLOCK_CLOSED); }

    public double getTargetRpm() { return targetRpm; }
    public double getCurrentRpm() { return currentRpm; }
    /** Last F sent to the hub (0 = none yet). */
    public double getHubF() { return Double.isNaN(lastF) ? 0 : lastF; }
    public double getLastLowestRpm() { return lastLowestRpm; }
    public double getLastRecoverSec() { return lastRecoverSec; }
    public double getLastOvershootRpm() { return lastOvershootRpm; }
    public int getShotsMeasured() { return shotsMeasured; }
    public double getBatteryVoltage() { return batteryVolts; }
    public double getFlywheelCurrent() { return motor.getCurrent(CurrentUnit.AMPS); }
}
