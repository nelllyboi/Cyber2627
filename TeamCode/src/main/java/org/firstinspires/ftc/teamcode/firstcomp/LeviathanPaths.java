package org.firstinspires.ftc.teamcode.firstcomp;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import static com.pedropathing.api.Paths.line;

/**
 * Paths for Leviathan Auto, from the Pedro visualizer (2026-12-06).
 * Drawn for the BLUE side; used as-is (no mirroring). Inches and degrees, robot center.
 */
public class LeviathanPaths {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---- PUT POSES HERE (x, y, heading) ----
    private final Pose start = pose(62, 132.5, 270);
    private final Pose point1 = pose(57.0654, 132.5, 270);     // shoot from here (end of path 1)
    private final Pose point2 = pose(57.1994, 114.4778, 270);
    private final Pose point3 = pose(10.9287, 88.3935, 270);   // end of auto

    private Pose pose(double x, double y, double heading) {
        return poseFactory.of(x, y, heading);
    }

    public Pose start() {
        return start;
    }

    /** All paths in driving order. The preloads are shot at the end of path 1. */
    public Path[] all() {
        return new Path[]{
                // ---- PUT PATHS HERE ----
                line(start, point1).linear(start, point1),
                line(point1, point2).linear(point1, point2),
                line(point2, point3).linear(point2, point3),
        };
    }
}
