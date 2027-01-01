package org.firstinspires.ftc.teamcode;

import com.pedropathing.controllers.Controller;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;

public class TeleOpDriveControlsTest {
    private static final double EPS = 1e-9;
    private TeleOpDriveControls controls;

    @Before
    public void setUp() {
        controls = new TeleOpDriveControls(Controller.proportional(1), 0, 0);
        controls.reset(0);
    }

    @Test
    public void fieldForwardBecomesRobotRightWhenFacingLeft() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.forward = 1;
        TeleOpDriveControls.Command command = update(input, Math.PI / 2, 0);
        assertEquals(0, command.powers.forward(), EPS);
        assertEquals(-1, command.powers.strafe(), EPS);
    }

    @Test
    public void slowDiagonalPreservesDirectionAndLimitsTranslation() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.forward = 1;
        input.left = 1;
        input.slowTrigger = 1;
        TeleOpDriveControls.Command command = update(input, 0, 0);
        assertEquals(TeleOpDriveControls.SLOW_SCALE,
                Math.hypot(command.powers.forward(), command.powers.strafe()), EPS);
        assertEquals(command.powers.forward(), command.powers.strafe(), EPS);
    }

    @Test
    public void tinyIntentionalInputInSlowModeStillReleasesHold() {
        enableHold();
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.forward = TeleOpDriveControls.DEADBAND + 0.01;
        input.slowTrigger = 1;
        TeleOpDriveControls.Command command = controls.update(input, 0, 0, 0, 1, true);
        assertEquals(TeleOpDriveControls.Mode.MANUAL, command.mode);
        assertTrue(command.powers.forward() > 0);
        assertEquals(TeleOpDriveControls.SLOW_SCALE, command.speedScale, EPS);
    }

    @Test
    public void holdToggleOnlyRespondsToNewPresses() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.toggleHold = true;
        update(input, 0, 0);
        update(input, 0, 0.1);
        assertTrue(controls.holdEnabled());
        update(new TeleOpDriveControls.Input(), 0, 0.2);
        update(input, 0, 0.3);
        assertFalse(controls.holdEnabled());
    }

    @Test
    public void holdWaitsForTranslationAndRotationToSettle() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.toggleHold = true;
        assertEquals(TeleOpDriveControls.Mode.SETTLING,
                controls.update(input, 0, 2, 0, 0, false).mode);
        assertEquals(TeleOpDriveControls.Mode.SETTLING,
                controls.update(new TeleOpDriveControls.Input(), 0, 0, 0.2, 0.1, false).mode);
        assertEquals(TeleOpDriveControls.Mode.HOLD,
                controls.update(new TeleOpDriveControls.Input(), 0, 0, 0, 0.2, false).mode);
    }

    @Test
    public void activeHoldIsRetainedWhenRobotIsPushed() {
        enableHold();
        assertEquals(TeleOpDriveControls.Mode.HOLD,
                controls.update(new TeleOpDriveControls.Input(), 0.2, 2, 0.3, 1, true).mode);
    }

    @Test
    public void manualTurnCancelsSnapAndDoesNotResumeItOnRelease() {
        TeleOpDriveControls.Input snap = new TeleOpDriveControls.Input();
        snap.leftHeading = true;
        assertEquals(TeleOpDriveControls.Mode.SNAP, update(snap, 0, 0).mode);
        TeleOpDriveControls.Input manual = new TeleOpDriveControls.Input();
        manual.turn = -0.5;
        TeleOpDriveControls.Command command = update(manual, 0, 0.1);
        assertEquals(TeleOpDriveControls.Mode.MANUAL, command.mode);
        assertTrue(command.powers.turn() < 0);
        assertEquals(TeleOpDriveControls.Mode.MANUAL,
                update(new TeleOpDriveControls.Input(), 0, 0.2).mode);
    }

    @Test
    public void snapAllowsTranslationAndCapsTurnPower() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.leftHeading = true;
        input.forward = 1;
        TeleOpDriveControls.Command command = update(input, 0, 0);
        assertEquals(TeleOpDriveControls.Mode.SNAP, command.mode);
        assertEquals(1, command.powers.forward(), EPS);
        assertEquals(TeleOpDriveControls.MAX_SNAP_TURN, command.powers.turn(), EPS);
    }

    @Test
    public void cancelOverridesSimultaneousHoldAndSnapButtons() {
        enableHold();
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.cancel = true;
        input.toggleHold = true;
        input.leftHeading = true;
        TeleOpDriveControls.Command command = update(input, 0, 1);
        assertEquals(TeleOpDriveControls.Mode.MANUAL, command.mode);
        assertFalse(controls.holdEnabled());
        assertEquals(0, command.powers.turn(), EPS);
    }

    @Test
    public void snapUsesShortestTurnAcrossHeadingWrap() {
        controls.reset(Math.toRadians(170));
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.up = true;
        TeleOpDriveControls.Command command = update(input, Math.toRadians(-170), 0);
        assertEquals(TeleOpDriveControls.Mode.SNAP, command.mode);
        assertTrue(command.powers.turn() < 0);
    }

    @Test
    public void snapBrakesBeforeOvershootingTarget() {
        controls = new TeleOpDriveControls(Controller.proportional(1), 0.2, 0);
        controls.reset(0);
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.up = true;
        TeleOpDriveControls.Command command = controls.update(input, -0.1, 0, 1, 0, false);
        assertEquals(TeleOpDriveControls.Mode.SNAP, command.mode);
        assertTrue(command.powers.turn() < 0);
    }

    @Test
    public void snapTimesOutAndRestoresManualControl() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.leftHeading = true;
        update(input, 0, 0);
        TeleOpDriveControls.Command command = update(new TeleOpDriveControls.Input(), 0,
                TeleOpDriveControls.SNAP_TIMEOUT_SECONDS);
        assertEquals(TeleOpDriveControls.Mode.MANUAL, command.mode);
        assertEquals(0, command.powers.turn(), EPS);
        assertTrue(controls.snapTimedOut());
    }

    @Test
    public void heldDpadDoesNotRestartCompletedSnap() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.up = true;
        assertEquals(TeleOpDriveControls.Mode.MANUAL, update(input, 0, 0).mode);
        assertEquals(TeleOpDriveControls.Mode.MANUAL, update(input, 0.2, 0.1).mode);
    }

    @Test
    public void resetForwardChangesDriverFrameAndCancelsSnap() {
        TeleOpDriveControls.Input snap = new TeleOpDriveControls.Input();
        snap.leftHeading = true;
        update(snap, 0, 0);
        TeleOpDriveControls.Input reset = new TeleOpDriveControls.Input();
        reset.resetForward = true;
        reset.forward = 1;
        TeleOpDriveControls.Command command = update(reset, 1.3, 0.1);
        assertEquals(TeleOpDriveControls.Mode.MANUAL, command.mode);
        assertEquals(1.3, controls.fieldForwardHeading(), EPS);
        assertEquals(1, command.powers.forward(), EPS);
        assertEquals(0, command.powers.strafe(), EPS);
    }

    @Test
    public void dpadTargetsAreRelativeToDriverForward() {
        for (int direction = 0; direction < 4; direction++) {
            controls.reset(0.7);
            TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
            input.up = direction == 0;
            input.leftHeading = direction == 1;
            input.down = direction == 2;
            input.rightHeading = direction == 3;
            update(input, 0.7, 0);
            double difference = controls.targetHeading() - (0.7 + direction * Math.PI / 2);
            assertEquals(0, Math.atan2(Math.sin(difference), Math.cos(difference)), EPS);
        }
    }

    @Test
    public void stickNoiseDoesNotCommandMovement() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.forward = 0.04;
        input.left = -0.04;
        input.turn = 0.03;
        TeleOpDriveControls.Command command = update(input, 0, 0);
        assertEquals(0, command.powers.forward(), EPS);
        assertEquals(0, command.powers.strafe(), EPS);
        assertEquals(0, command.powers.turn(), EPS);
    }

    @Test
    public void heldHoldAndSnapButtonsAtStartRequireReleaseAndFreshPress() {
        TeleOpDriveControls.Input held = new TeleOpDriveControls.Input();
        held.toggleHold = true;
        held.leftHeading = true;
        controls.reset(0, held);

        TeleOpDriveControls.Command command = update(held, 0, 0);
        assertEquals(TeleOpDriveControls.Mode.MANUAL, command.mode);
        assertFalse(controls.holdEnabled());
        assertEquals(0, command.powers.turn(), EPS);
        assertEquals(TeleOpDriveControls.Mode.MANUAL, update(held, 0.2, 0.1).mode);

        update(new TeleOpDriveControls.Input(), 0, 0.2);
        assertEquals(TeleOpDriveControls.Mode.SNAP, update(held, 0, 0.3).mode);
        assertTrue(controls.holdEnabled());
    }

    @Test
    public void heldResetButtonDoesNotChangeForwardUntilFreshPress() {
        TeleOpDriveControls.Input held = new TeleOpDriveControls.Input();
        held.resetForward = true;
        controls.reset(0.7, held);
        update(held, 1.2, 0);
        assertEquals(0.7, controls.fieldForwardHeading(), EPS);

        update(new TeleOpDriveControls.Input(), 1.2, 0.1);
        update(held, 1.2, 0.2);
        assertEquals(1.2, controls.fieldForwardHeading(), EPS);
    }

    @Test
    public void heldAssistButtonsDoNotBlockManualDrivingAfterStart() {
        TeleOpDriveControls.Input held = new TeleOpDriveControls.Input();
        held.toggleHold = true;
        held.leftHeading = true;
        held.forward = 1;
        controls.reset(0, held);
        TeleOpDriveControls.Command command = update(held, 0, 0);
        assertEquals(TeleOpDriveControls.Mode.MANUAL, command.mode);
        assertEquals(1, command.powers.forward(), EPS);
        assertEquals(0, command.powers.turn(), EPS);
    }

    private void enableHold() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.toggleHold = true;
        update(input, 0, 0);
    }

    private TeleOpDriveControls.Command update(TeleOpDriveControls.Input input,
                                               double heading, double seconds) {
        return controls.update(input, heading, 0, 0, seconds, false);
    }
}
