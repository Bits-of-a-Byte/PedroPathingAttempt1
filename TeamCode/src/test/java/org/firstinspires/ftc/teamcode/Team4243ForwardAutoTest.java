package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class Team4243ForwardAutoTest {
    private static final double EPSILON = 1e-8;

    @Test
    public void pathMovesSixteenInchesForwardWithoutTurning() {
        Path path = Team4243ForwardAuto.forwardPath();

        for (int sample = 0; sample <= 4; sample++) {
            Pose pose = path.get(sample / 4.0);
            assertEquals(4.0 * sample, pose.x(), EPSILON);
            assertEquals(0.0, pose.y(), EPSILON);
            assertEquals(0.0, pose.heading(), EPSILON);
        }
    }
}
