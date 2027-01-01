package org.firstinspires.ftc.teamcode;

import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

public class FlowerControlsTest {
    private static final double EPS = 1e-8;
    private FlowerControls controls;

    @Before
    public void setUp() {
        controls = new FlowerControls(0.30, 0.40, 0.75, 1.0);
        controls.reset();
    }

    @Test
    public void idleHoldsHome() {
        assertEquals(0.30, controls.update(false, false, 0), EPS);
        assertEquals(0.30, controls.update(false, false, 10), EPS);
    }

    @Test
    public void heldASweepsContinuouslyBetweenAbsoluteEndpoints() {
        assertEquals(0.40, controls.update(true, false, 0), EPS);
        assertEquals(0.4512563132923542, controls.update(true, false, 0.25), EPS);
        assertEquals(0.575, controls.update(true, false, 0.5), EPS);
        assertEquals(0.75, controls.update(true, false, 1), EPS);
        assertEquals(0.575, controls.update(true, false, 1.5), EPS);
        assertEquals(0.40, controls.update(true, false, 2), EPS);
        assertEquals(0.75, controls.update(true, false, 3), EPS);
    }

    @Test
    public void releaseImmediatelyReturnsHomeAndNextHoldRestartsAtPointFour() {
        controls.update(true, false, 2);
        assertEquals(0.75, controls.update(true, false, 3), EPS);
        assertEquals(0.30, controls.update(false, false, 3.001), EPS);
        assertEquals(0.40, controls.update(true, false, 3.01), EPS);
    }

    @Test
    public void longHoldsAndSkippedLoopsNeverLeaveTheSweepRange() {
        controls.update(true, false, 0);
        assertEquals(0.75, controls.update(true, false, 101), EPS);
        for (int i = 0; i < 1000; i++) {
            double position = controls.update(true, false, 200 + i * 0.47);
            assertTrue(position >= 0.40 && position <= 0.75);
        }
    }

    @Test
    public void bOverridesAAndRequiresReleaseBeforeRestarting() {
        controls.update(true, false, 0);
        assertEquals(0.30, controls.update(true, true, 0.5), EPS);
        assertEquals(0.30, controls.update(true, false, 0.6), EPS);
        assertEquals(0.30, controls.update(false, false, 0.7), EPS);
        assertEquals(0.40, controls.update(true, false, 0.8), EPS);
    }

    @Test
    public void invalidOrResetClockReturnsHome() {
        assertEquals(0.30, controls.update(true, false, Double.NaN), EPS);
        assertEquals(0.30, controls.update(true, false, 1), EPS);
        controls.update(false, false, 2);
        controls.update(true, false, 5);
        assertEquals(0.30, controls.update(true, false, 4), EPS);
    }

    @Test
    public void rejectsInvalidServoPositionsAndDurations() {
        assertThrows(IllegalArgumentException.class,
                () -> new FlowerControls(-0.1, 0.4, 0.75, 1));
        assertThrows(IllegalArgumentException.class,
                () -> new FlowerControls(0.3, 0.4, 1.1, 1));
        assertThrows(IllegalArgumentException.class,
                () -> new FlowerControls(0.3, 0.75, 0.4, 1));
        assertThrows(IllegalArgumentException.class,
                () -> new FlowerControls(0.3, 0.4, 0.75, 0));
    }
}
