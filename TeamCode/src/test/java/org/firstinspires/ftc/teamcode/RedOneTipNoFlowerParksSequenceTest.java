package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class RedOneTipNoFlowerParksSequenceTest {
    private static final double EPS = 1e-9;

    @Test
    public void waitsForGatesAndArrivalBeforeFeeding() {
        RedOneTipNoFlowerParksSequence sequence = new RedOneTipNoFlowerParksSequence(6);
        sequence.start(0);
        assertEquals(RedOneTipNoFlowerParksSequence.Stage.GATES_SETTLING, sequence.stage());
        assertCommand(sequence.output(), 0, 0, 0, 0, 0, 0, 2800, 0);

        assertFalse(sequence.update(0.49, true));
        assertTrue(sequence.update(0.5, false));
        assertEquals(RedOneTipNoFlowerParksSequence.Stage.DRIVING_TO_PATH_1, sequence.stage());
        assertFalse(sequence.update(5, false));
        assertCommand(sequence.output(), 0, 0, 0, 0, 0, 0, 2800, 0);

        assertTrue(sequence.update(6, true));
        assertEquals(RedOneTipNoFlowerParksSequence.Stage.FEEDING_PRELOAD, sequence.stage());
        assertCommand(sequence.output(), 0, 0, 0, 0, -1, -1, 2800, 1);
        assertMatchesTeleOp(sequence.output(), false, false);
    }

    @Test
    public void feedsThenRunsRearAndFrontForTheirFullDurations() {
        RedOneTipNoFlowerParksSequence sequence = new RedOneTipNoFlowerParksSequence(6);
        sequence.start(0);
        sequence.update(0.5, false);
        sequence.update(2, true);

        assertFalse(sequence.update(3.49, false));
        assertTrue(sequence.update(3.5, false));
        assertEquals(RedOneTipNoFlowerParksSequence.Stage.RUNNING_REAR_INTAKE, sequence.stage());
        assertCommand(sequence.output(), 0, -0.8, 0, -1, -1, -1, 2800, 1);
        assertMatchesTeleOp(sequence.output(), false, true);

        assertFalse(sequence.update(5.49, false));
        assertTrue(sequence.update(5.5, false));
        assertEquals(RedOneTipNoFlowerParksSequence.Stage.RUNNING_FRONT_INTAKE, sequence.stage());
        assertCommand(sequence.output(), -0.8, 0, -1, 0, -1, -1, 2800, 1);
        assertMatchesTeleOp(sequence.output(), true, false);

        assertFalse(sequence.update(10.49, false));
        assertTrue(sequence.update(10.5, false));
        assertEquals(RedOneTipNoFlowerParksSequence.Stage.FOLLOWING_REMAINING_PATHS,
                sequence.stage());
        assertEquals(1, sequence.pathIndex());
        assertCommand(sequence.output(), 0, 0, 0, 0, 0, 0, 0, 0);
        assertFalse(sequence.update(11, false));
    }

    @Test
    public void delayedLoopDoesNotSkipEitherIntakeStage() {
        RedOneTipNoFlowerParksSequence sequence = new RedOneTipNoFlowerParksSequence(6);
        sequence.start(0);
        sequence.update(0.5, false);
        sequence.update(1, true);

        sequence.update(10, false);
        assertEquals(RedOneTipNoFlowerParksSequence.Stage.RUNNING_REAR_INTAKE, sequence.stage());
        assertFalse(sequence.update(11.99, false));
        sequence.update(12, false);
        assertEquals(RedOneTipNoFlowerParksSequence.Stage.RUNNING_FRONT_INTAKE, sequence.stage());
        assertFalse(sequence.update(16.99, false));
        sequence.update(17, false);
        assertEquals(RedOneTipNoFlowerParksSequence.Stage.FOLLOWING_REMAINING_PATHS,
                sequence.stage());
    }

    @Test
    public void continuesThroughPathsTwoToSixAfterTheIntakes() {
        RedOneTipNoFlowerParksSequence sequence = new RedOneTipNoFlowerParksSequence(6);
        sequence.start(0);
        sequence.update(0.5, false);
        assertTrue(sequence.followingPath());
        assertEquals(0, sequence.pathIndex());
        sequence.update(1, true);
        sequence.update(3, false);
        sequence.update(6, false);
        sequence.update(20, false);

        for (int path = 1; path < 6; path++) {
            assertEquals(RedOneTipNoFlowerParksSequence.Stage.FOLLOWING_REMAINING_PATHS,
                    sequence.stage());
            assertTrue(sequence.followingPath());
            assertEquals(path, sequence.pathIndex());
            assertCommand(sequence.output(), 0, 0, 0, 0, 0, 0, 0, 0);
            assertFalse(sequence.update(20 + path, false));
            assertTrue(sequence.update(20 + path, true));
        }
        assertEquals(RedOneTipNoFlowerParksSequence.Stage.FINISHED, sequence.stage());
        assertFalse(sequence.followingPath());
    }

    private static void assertMatchesTeleOp(OperatorControls.Output actual,
                                            boolean front, boolean back) {
        OperatorControls controls = new OperatorControls();
        controls.reset(new OperatorControls.Input());
        OperatorControls.Input input = new OperatorControls.Input();
        input.toggleLauncher = true;
        input.universalTransferForward = true;
        input.frontBumper = front;
        input.backBumper = back;
        OperatorControls.Output expected = controls.update(input);
        assertCommand(actual, expected.frontIntake, expected.backIntake,
                expected.frontTransfers, expected.backTransfers,
                expected.frontMiddleTransfer, expected.backMiddleTransfer,
                expected.launcherRpm, expected.middleTransfer);
    }

    private static void assertCommand(OperatorControls.Output output,
                                      double frontIntake, double backIntake,
                                      double frontTransfers, double backTransfers,
                                      double frontMiddle, double backMiddle,
                                      double launcherRpm, double middleTransfer) {
        assertEquals(frontIntake, output.frontIntake, EPS);
        assertEquals(backIntake, output.backIntake, EPS);
        assertEquals(frontTransfers, output.frontTransfers, EPS);
        assertEquals(backTransfers, output.backTransfers, EPS);
        assertEquals(frontMiddle, output.frontMiddleTransfer, EPS);
        assertEquals(backMiddle, output.backMiddleTransfer, EPS);
        assertEquals(launcherRpm, output.launcherRpm, EPS);
        assertEquals(middleTransfer, output.middleTransfer, EPS);
        assertEquals(OperatorControls.GateCommand.NONE, output.gates);
    }
}
