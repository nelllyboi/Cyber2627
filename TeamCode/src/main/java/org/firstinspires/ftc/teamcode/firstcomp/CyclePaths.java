package org.firstinspires.ftc.teamcode.firstcomp;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

/** Red-side autonomous paths used by CycleAuto. */
public class CyclePaths {
    private static final double FIELD_CENTER_X = 72.0;

    private final PoseFactory poseFactory;
    private final Pose start;
    private final Pose point1;
    private final Pose point2Start;
    private final Pose point2;
    private final Pose point3Start;
    private final Pose point3;
    private final Pose point4Start;
    private final Pose point4;
    private final Pose point5Start;
    private final Pose point5;
    private final Pose point6Start;
    private final Pose point6;
    private final Pose point7Start;
    private final Pose point7;
    private final Pose point8Start;
    private final Pose point8;
    private final Pose point9Start;
    private final Pose point9;
    private final Pose point10Start;
    private final Pose point10;
    private final Pose point10Control1;

    public CyclePaths(boolean blue) {
        poseFactory = blue
                ? PoseFactory.degrees().mirrorX(FIELD_CENTER_X)
                : PoseFactory.degrees();

        start = pose(55, 9, 90);
        point1 = pose(57, 9, 90);
        point2Start = pose(57, 9, 90);
        point2 = pose(57, 20, 180);
        point3Start = pose(57, 20, 180);
        point3 = pose(57, 9, 180);
        point4Start = pose(57, 9, 180);
        point4 = pose(8, 9, 180);
        point5Start = pose(8, 9, 180);
        point5 = pose(24, 9, 180);
        point6Start = pose(24, 9, 180);
        point6 = pose(8, 9, 180);
        point7Start = pose(8, 9, 180);
        point7 = pose(57, 9, 180);
        point8Start = pose(57, 9, 180);
        point8 = pose(57, 20, 180);
        point9Start = pose(57, 20, 90);
        point9 = pose(57, 9, 90);
        point10Start = pose(57, 9, 90);
        point10 = pose(10.9, 101.1, 270);
        point10Control1 = pose(14.77, 65.82, 0);
    }

    private Pose pose(double x, double y, double heading) {
        return poseFactory.of(x, y, heading);
    }

    public Pose start() {
        return start;
    }

    /** All paths in driving order. Path 1 ends at the shooting location. */
    public Path[] all() {
        return new Path[]{
                line(start, point1).linear(start, point1),
                line(point2Start, point2).linear(point2Start, point2),
                line(point3Start, point3).linear(point3Start, point3),
                line(point4Start, point4).linear(point4Start, point4),
                line(point5Start, point5).linear(point5Start, point5),
                line(point6Start, point6).linear(point6Start, point6),
                line(point7Start, point7).linear(point7Start, point7),
                line(point8Start, point8).linear(point8Start, point8),
                line(point9Start, point9).linear(point9Start, point9),
                curve(point10Start, point10Control1, point10).linear(point10Start, point10)
        };
    }
}