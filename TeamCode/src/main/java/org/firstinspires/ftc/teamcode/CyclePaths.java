package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Auto paths drawn 2026-12-02 (robot center, inches and degrees). Written for RED;
 * BLUE is the mirror image across x = 72. Used by CycleAuto.
 */
public class CyclePaths {
    private static final double FIELD_CENTER_X = 72.0;

    private static final double[] START           = {55, 9, 90};
    private static final double[] POINT_1         = {57, 9, 90};
    private static final double[] POINT_2         = {8, 20, 270};
    private static final double[] POINT_2_CONTROL = {37.89, 21.0704, 0};  // heading unused
    private static final double[] POINT_3         = {8, 14, 270};
    private static final double[] POINT_4         = {8, 20, 270};
    private static final double[] POINT_5         = {8, 14, 270};
    private static final double[] POINT_6         = {57, 9, 90};
    private static final double[] POINT_6_CONTROL = {37.6647, 24.4206, 0}; // heading unused
    private static final double[] POINT_7         = {25, 48, 180};
    private static final double[] POINT_8         = {18, 48, 180};
    private static final double[] POINT_9         = {25, 48, 180};
    private static final double[] POINT_10        = {18, 48, 180};
    private static final double[] POINT_11        = {57, 9, 90};
    private static final double[] POINT_12        = {12.1505, 106.2318, 270};
    private static final double[] POINT_12_CONTROL = {14.7719, 65.8232, 0}; // heading unused

    private final PoseFactory poses;
    private final Pose start, point1, point2, point2Control, point3, point4, point5, point6, point6Control;
    private final Pose point7, point8, point9, point10, point11, point12, point12Control;

    public CyclePaths(boolean blue) {
        poses = blue ? PoseFactory.degrees().mirrorX(FIELD_CENTER_X) : PoseFactory.degrees();
        start = pose(START);
        point1 = pose(POINT_1);
        point2 = pose(POINT_2);
        point2Control = pose(POINT_2_CONTROL);
        point3 = pose(POINT_3);
        point4 = pose(POINT_4);
        point5 = pose(POINT_5);
        point6 = pose(POINT_6);
        point6Control = pose(POINT_6_CONTROL);
        point7 = pose(POINT_7);
        point8 = pose(POINT_8);
        point9 = pose(POINT_9);
        point10 = pose(POINT_10);
        point11 = pose(POINT_11);
        point12 = pose(POINT_12);
        point12Control = pose(POINT_12_CONTROL);
    }

    private Pose pose(double[] p) { return poses.of(p[0], p[1], p[2]); }

    public Pose start() { return start; }

    /** All paths, in driving order. */
    public Path[] all() {
        return new Path[]{
                Paths.line(start, point1).linear(start, point1),
                Paths.curve(point1, point2Control, point2).linear(point1, point2),
                Paths.line(point2, point3).linear(point2, point3),
                Paths.line(point3, point4).linear(point3, point4),
                Paths.line(point4, point5).linear(point4, point5),
                Paths.curve(point5, point6Control, point6).linear(point5, point6),
                Paths.line(point6, point7).linear(point6, point7),
                Paths.line(point7, point8).linear(point7, point8),
                Paths.line(point8, point9).linear(point8, point9),
                Paths.line(point9, point10).linear(point9, point10),
                Paths.line(point10, point11).linear(point10, point11),
                Paths.curve(point11, point12Control, point12).linear(point11, point12),
        };
    }
}
