package org.firstinspires.ftc.teamcode.firstcomp;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import static com.pedropathing.api.Paths.line;

/**
 * Paths for Park Auto (start against the wall, drive to our LOADING ZONE).
 * RED coordinates, inches and degrees, robot center. Also used on BLUE: the field is rotated
 * 180 deg, so the same moves work from the matching blue start spot.
 *
 * Red park path from the Pedro visualizer (2026-12-05): one straight line.
 * To change it, edit the poses in the constructor and the paths in all().
 */
public class ParkPaths {
    private final PoseFactory poseFactory;
    private final Pose start;
    private final Pose park;

    public ParkPaths() {
        poseFactory = PoseFactory.degrees();

        // ---- PUT POSES HERE (x, y, heading) ----
        start = pose(14.6781, 133.9276, 270); // robot against the wall
        park = pose(10, 94.2188, 270);       // parking spot
    }

    private Pose pose(double x, double y, double heading) {
        return poseFactory.of(x, y, heading);
    }

    public Pose start() {
        return start;
    }

    /** All paths in driving order. */
    public Path[] all() {
        return new Path[]{
                // ---- PUT PATHS HERE ----
                line(start, park).linear(start, park),
        };
    }
}
