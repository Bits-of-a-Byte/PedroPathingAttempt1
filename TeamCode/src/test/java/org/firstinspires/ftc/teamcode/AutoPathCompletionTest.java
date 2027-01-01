package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.junit.Test;

import static org.junit.Assert.*;

public class AutoPathCompletionTest {
    private static final double EPS = 1e-8;

    @Test
    public void settledRobotInsideTolerancesHasArrived() {
        assertTrue(AutoPathCompletion.reached(
                new Pose(0.3, 0.4, Math.toRadians(2)), Pose.zero(), 0.5, Math.toRadians(2)));
    }

    @Test
    public void completionTimeoutCannotSubstituteForBeingAtEndpoint() {
        assertFalse(AutoPathCompletion.reached(new Pose(10, 0, 0), Pose.zero(), 0, 0));
        assertFalse(AutoPathCompletion.reached(
                new Pose(0, 0, Math.toRadians(10)), Pose.zero(), 0, 0));
    }

    @Test
    public void robotPassingThroughEndpointMustSlowBeforeAdvancing() {
        assertFalse(AutoPathCompletion.reached(Pose.zero(), Pose.zero(), 2, 0));
        assertFalse(AutoPathCompletion.reached(Pose.zero(), Pose.zero(), 0, Math.toRadians(6)));
    }

    @Test
    public void arrivalUsesShortestHeadingDifferenceAcrossWrap() {
        assertTrue(AutoPathCompletion.reached(
                new Pose(0, 0, Math.toRadians(179)),
                new Pose(0, 0, Math.toRadians(-179)), 0, 0));
    }

    @Test
    public void invalidLocalizationCannotReportArrival() {
        assertFalse(AutoPathCompletion.reached(new Pose(Double.NaN, 0, 0), Pose.zero(), 0, 0));
        assertFalse(AutoPathCompletion.reached(Pose.zero(), Pose.zero(), Double.NaN, 0));
        assertFalse(AutoPathCompletion.reached(Pose.zero(), Pose.zero(), 0, Double.POSITIVE_INFINITY));
        assertFalse(AutoPathCompletion.reached(Pose.zero(), new Pose(0, 0, Double.NaN), 0, 0));
    }

    @Test
    public void allSixRouteSegmentsAreContinuousAndHoldNinetyDegrees() {
        RedOneTipNoFlowerParksPaths route = new RedOneTipNoFlowerParksPaths();
        Path[] paths = {
                route.path1(), route.path2(), route.path3(),
                route.path4(), route.path5(), route.path6()
        };
        Pose previousEnd = route.startPose();
        for (Path path : paths) {
            Pose start = path.get(0);
            assertEquals(previousEnd.x(), start.x(), EPS);
            assertEquals(previousEnd.y(), start.y(), EPS);
            for (int sample = 0; sample <= 100; sample++) {
                Pose pose = path.get(sample / 100.0);
                assertTrue(Double.isFinite(pose.x()));
                assertTrue(Double.isFinite(pose.y()));
                assertEquals(Math.PI / 2, pose.heading(), EPS);
            }
            previousEnd = path.get(1);
        }
        assertEquals(8.5076, previousEnd.x(), EPS);
        assertEquals(93.1395, previousEnd.y(), EPS);
    }

    @Test
    public void parkingCurveUsesTheSpecifiedControlPoint() {
        Pose midpoint = new RedOneTipNoFlowerParksPaths().path6().get(0.5);
        assertEquals(21.395025, midpoint.x(), EPS);
        assertEquals(46.1262, midpoint.y(), EPS);
    }
}
