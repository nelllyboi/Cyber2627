package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Flywheel speed from encoder POSITION change over the last windowSec seconds
 * (Option A). A longer window means smaller RPM steps than the hub's getVelocity(),
 * at the cost of about windowSec / 2 of delay.
 *
 * Uses the real time of each reading (System.nanoTime), so uneven loop times
 * don't turn into fake speed jumps.
 */
public class PositionWindowRpm {

    private static final int SIZE = 256; // enough for a 0.25 s window at a 1 ms loop

    private final long[] timesNs = new long[SIZE];
    private final double[] positions = new double[SIZE];
    private int newest = -1; // index of the newest sample, -1 = empty
    private int count = 0;

    /** Clear history (call when the flywheel starts or this mode is switched on). */
    public void reset() {
        newest = -1;
        count = 0;
    }

    /**
     * Add the latest encoder position (ticks, already sign-corrected) and return RPM.
     *
     * @param positionTicks encoder position in ticks
     * @param ticksPerRev   encoder ticks per flywheel revolution
     * @param windowSec     how far back to measure from
     * @param fallbackRpm   returned until there is enough history (e.g. the hub's reading)
     */
    public double update(double positionTicks, double ticksPerRev, double windowSec, double fallbackRpm) {
        long now = System.nanoTime();
        newest = (newest + 1) % SIZE;
        timesNs[newest] = now;
        positions[newest] = positionTicks;
        if (count < SIZE) count++;

        // Walk back to the newest sample that is at least windowSec old.
        long windowNs = (long) (windowSec * 1e9);
        int idx = newest;
        for (int i = 1; i < count; i++) {
            int j = (newest - i + SIZE) % SIZE;
            idx = j;
            if (now - timesNs[j] >= windowNs) break;
        }
        // Forget samples older than the one we used.
        int used = (newest - idx + SIZE) % SIZE + 1;
        count = Math.min(count, used);

        double dtSec = (now - timesNs[idx]) / 1e9;
        if (idx == newest || dtSec < windowSec * 0.5) return fallbackRpm; // not enough history yet
        return (positionTicks - positions[idx]) / ticksPerRev / dtSec * 60.0;
    }
}
