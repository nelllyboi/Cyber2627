package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/**
 * Pedro localizer that does its own position math from the raw pod counts and the Pinpoint's gyro.
 * It doesn't use the Pinpoint's own X/Y (Pose Test numbers looked wrong on 2026-12-01 while raw pods were right).
 *
 * Pose: inches and radians. Robot must sit still while this is created (gyro calibrates).
 */
public class RawPodLocalizer implements Localizer {
    // goBILDA 4-bar pod: 2000 counts per turn, 32 mm wheel
    private static final double TICKS_PER_INCH = 2000 / (Math.PI * 32.0) * 25.4;
    private static final int RESET_MS = 500;
    // A pod can't roll this far in one loop, so a bigger jump is treated as a bad read.
    private static final double MAX_STEP_IN = 12;
    // This many bad reads in a row = accept the new count as the starting point.
    private static final int MAX_BAD_READS = 5;
    private static final double VELOCITY_SMOOTHING_SEC = 0.03;

    private final GoBildaPinpointDriver pinpoint;
    private final double forwardPodLeft; // in, + = left of center
    private final double strafePodFront; // in, + = in front of center

    private double x, y, heading;
    private double vx, vy;
    private double lastForward, lastStrafe, lastHeading;
    private long lastNanos;
    private int badInARow = 0;
    private int badReads = 0;
    private MotionState state = MotionState.zero();

    public RawPodLocalizer(HardwareMap hardwareMap, PinpointConfig config) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, config.name.get());
        DistanceUnit unit = config.offsetUnits.get();
        forwardPodLeft = DistanceUnit.INCH.fromUnit(unit, config.xPodOffset.get());
        strafePodFront = DistanceUnit.INCH.fromUnit(unit, config.yPodOffset.get());
        // Only so the Pinpoint's own X/Y can be shown next to ours
        pinpoint.setOffsets(config.xPodOffset.get(), config.yPodOffset.get(), unit);
        pinpoint.setEncoderResolution(config.podType.get());
        pinpoint.setEncoderDirections(config.xPodDirection.get(), config.yPodDirection.get());
        reset();
    }

    /** Recalibrates the gyro and starts again from (0, 0, 0). */
    @Override
    public void reset() {
        pinpoint.resetPosAndIMU();
        try {
            Thread.sleep(RESET_MS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
        pinpoint.update();
        readBaseline();
        setPose(Pose.zero());
    }

    private void readBaseline() {
        lastForward = getForwardPod();
        lastStrafe = getStrafePod();
        lastHeading = pinpoint.getHeading(AngleUnit.RADIANS);
        lastNanos = System.nanoTime();
    }

    @Override
    public void setPose(Pose pose) {
        x = pose.x();
        y = pose.y();
        heading = pose.heading();
        vx = 0;
        vy = 0;
        state = MotionState.ofVelocity(new Pose(x, y, heading), Velocity.zero());
    }

    @Override
    public void update() {
        pinpoint.update();
        double forward = getForwardPod();
        double strafe = getStrafePod();
        double gyro = pinpoint.getHeading(AngleUnit.RADIANS);

        if (Math.abs(forward - lastForward) > MAX_STEP_IN || Math.abs(strafe - lastStrafe) > MAX_STEP_IN) {
            badReads++;
            if (++badInARow >= MAX_BAD_READS) {
                readBaseline();
                badInARow = 0;
            }
            return;
        }
        badInARow = 0;

        double turn = AngleUnit.normalizeRadians(gyro - lastHeading);
        // Turning rolls the pods too; the offsets take that part out.
        double moveForward = forward - lastForward + forwardPodLeft * turn;
        double moveLeft = strafe - lastStrafe - strafePodFront * turn;

        // Robot direction halfway through this step
        double mid = heading + turn / 2;
        double dx = moveForward * Math.cos(mid) - moveLeft * Math.sin(mid);
        double dy = moveForward * Math.sin(mid) + moveLeft * Math.cos(mid);
        x += dx;
        y += dy;
        heading = AngleUnit.normalizeRadians(heading + turn);

        long now = System.nanoTime();
        double dt = (now - lastNanos) / 1e9;
        if (dt > 0) {
            double blend = dt / (VELOCITY_SMOOTHING_SEC + dt);
            vx += blend * (dx / dt - vx);
            vy += blend * (dy / dt - vy);
        }
        lastForward = forward;
        lastStrafe = strafe;
        lastHeading = gyro;
        lastNanos = now;

        state = MotionState.ofVelocity(new Pose(x, y, heading),
                new Velocity(vx, vy, pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS)));
    }

    @Override
    public MotionState state() { return state; }

    // The Pinpoint's own position, in inches. Not used for driving.
    public double getPinpointX() { return pinpoint.getPosX(DistanceUnit.INCH); }
    public double getPinpointY() { return pinpoint.getPosY(DistanceUnit.INCH); }

    /** Inches each pod wheel has rolled (raw counts, no offsets). */
    public double getForwardPod() { return pinpoint.getEncoderX() / TICKS_PER_INCH; }
    public double getStrafePod()  { return pinpoint.getEncoderY() / TICKS_PER_INCH; }
    public int getBadReads()      { return badReads; }
    public String getStatus()     { return String.valueOf(pinpoint.getDeviceStatus()); }
}
