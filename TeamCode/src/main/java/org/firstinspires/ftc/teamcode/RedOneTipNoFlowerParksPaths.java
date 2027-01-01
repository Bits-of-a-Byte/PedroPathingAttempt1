package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Exported red route; coordinates are inches and all path headings are 90 degrees. */
public final class RedOneTipNoFlowerParksPaths {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(7.7879, 31.1588, 90);
    private final Pose point1 = poseFactory.of(57.4675, 11.7251, 90);
    private final Pose point2 = poseFactory.of(7.8462, 20.1509, 90);
    private final Pose point3 = poseFactory.of(8.2407, 11.0055, 90);
    private final Pose point4 = poseFactory.of(10.9846, 14.7918, 90);
    private final Pose point5 = poseFactory.of(57.0725, 11.3653, 90);
    private final Pose point6 = poseFactory.of(8.5076, 93.1395, 90);
    private final Pose point6Control1 = poseFactory.of(10, 40, 0);

    public Pose startPose() {
        return start;
    }

    public Path path1() {
        return Paths.line(start, point1).constant(point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6).constant(point6);
    }
}
