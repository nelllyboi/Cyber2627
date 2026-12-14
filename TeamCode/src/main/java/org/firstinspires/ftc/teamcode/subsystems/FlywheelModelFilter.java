package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Model-based Kalman filter for flywheel RPM (Option B).
 *
 * Unlike KalmanFilter1D (which assumes the speed stays the same, so it can only average),
 * this one PREDICTS the next speed from the power we sent, using the measured flywheel model
 *     kA * dRPM/dt = u - kS - kV * RPM
 * (u = power at nominal voltage = power * battery / NOMINAL_VOLTAGE), then corrects the
 * prediction with the encoder reading. All gains are in the same "power at nominal voltage"
 * units as FlywheelPIDF.kS / kV.
 *
 *   a     = exp(-dt * kV / kA)
 *   pred  = a * rpm + (1 - a) / kV * (u - kS)
 *   pPred = a^2 * P + Q
 *   K     = pPred / (pPred + R)
 *   rpm   = pred + K * (measured - pred);  P = (1 - K) * pPred
 *
 * dt is the real time since the last update, so uneven loops are handled.
 */
public class FlywheelModelFilter {

    private double rpm = 0;   // filtered estimate
    private double p = 0;     // estimate variance (RPM^2)
    private double gain = 0;  // last K, for telemetry
    private double innovation = 0; // last (measured - predicted), for telemetry
    private long lastNs = 0;
    private boolean started = false;

    /** Start the estimate at this RPM with uncertainty r (call when the flywheel starts). */
    public void reset(double startRpm, double r) {
        rpm = startRpm;
        p = r;
        started = false;
        lastNs = System.nanoTime();
    }

    /**
     * @param measuredRpm   encoder RPM this loop
     * @param uLastLoop     power sent LAST loop, converted to nominal voltage (it acted during dt)
     * @param kS            static power (FlywheelPIDF.kS)
     * @param kV            power per RPM (FlywheelPIDF.kV)
     * @param kA            power per (RPM/s), from Flywheel Step Test. Must be > 0.
     * @param q             model uncertainty added per loop (RPM^2)
     * @param r             reading noise variance (RPM^2)
     * @return filtered RPM
     */
    public double update(double measuredRpm, double uLastLoop,
                         double kS, double kV, double kA, double q, double r) {
        long now = System.nanoTime();
        double dt = (now - lastNs) / 1e9;
        lastNs = now;

        // First call, or a long gap (paused / OpMode hiccup): just trust the reading.
        if (!started || dt <= 0 || dt > 0.25) {
            started = true;
            rpm = measuredRpm;
            p = r;
            gain = 1;
            innovation = 0;
            return rpm;
        }

        double a = Math.exp(-dt * kV / kA);
        double pred = a * rpm + (1 - a) / kV * (uLastLoop - kS);
        if (pred < 0) pred = 0; // friction can slow it to a stop, not backwards
        double pPred = a * a * p + q;

        gain = pPred / (pPred + r);
        innovation = measuredRpm - pred;
        rpm = pred + gain * innovation;
        p = (1 - gain) * pPred;
        return rpm;
    }

    public double getRpm() { return rpm; }
    public double getGain() { return gain; }
    /** measured - predicted on the last update. Big values = the model missed (e.g. a ball). */
    public double getInnovation() { return innovation; }
}
