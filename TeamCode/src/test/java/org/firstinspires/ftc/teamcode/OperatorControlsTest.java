package org.firstinspires.ftc.teamcode;

import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;

public class OperatorControlsTest {
    private static final double EPS = 1e-9;
    private OperatorControls controls;

    @Before
    public void setUp() {
        controls = new OperatorControls();
        controls.reset(new OperatorControls.Input());
    }

    @Test
    public void noInputStopsAllMotorsAndTransfers() {
        assertStopped(controls.update(new OperatorControls.Input()));
    }

    @Test
    public void frontBumperTogglesOncePerPressAndStaysOnAfterRelease() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.frontBumper = true;
        assertFrontReverse(controls.update(input));
        assertFrontReverse(controls.update(input));
        assertFrontReverse(controls.update(new OperatorControls.Input()));
        assertStopped(controls.update(input));
    }

    @Test
    public void rearBumperTogglesOncePerPressAndStaysOnAfterRelease() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.backBumper = true;
        assertBackReverse(controls.update(input));
        assertBackReverse(controls.update(input));
        assertBackReverse(controls.update(new OperatorControls.Input()));
        assertStopped(controls.update(input));
    }

    @Test
    public void bothIntakesToggleIndependently() {
        OperatorControls.Input both = new OperatorControls.Input();
        both.frontBumper = true;
        both.backBumper = true;
        OperatorControls.Output output = controls.update(both);
        assertFrontReverse(output);
        assertBackReverse(output);
        controls.update(new OperatorControls.Input());

        OperatorControls.Input front = new OperatorControls.Input();
        front.frontBumper = true;
        output = controls.update(front);
        assertEquals(0, output.frontIntake, EPS);
        assertEquals(0, output.frontTransfers, EPS);
        assertBackReverse(output);
        controls.update(new OperatorControls.Input());

        OperatorControls.Input back = new OperatorControls.Input();
        back.backBumper = true;
        assertStopped(controls.update(back));
    }

    @Test
    public void frontTriggerRunsForwardWhileHeldWithToggleOff() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.frontTrigger = 0.6;
        OperatorControls.Output output = controls.update(input);
        assertEquals(0.6 * OperatorControls.INTAKE_POWER1, output.frontIntake, EPS);
        assertEquals(OperatorControls.TRANSFER_POWER, output.frontTransfers, EPS);
        assertEquals(0, output.backIntake, EPS);
        assertEquals(0, output.backTransfers, EPS);
        assertStopped(controls.update(new OperatorControls.Input()));
    }

    @Test
    public void rearTriggerRunsForwardWhileHeldWithToggleOff() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.backTrigger = 0.5;
        OperatorControls.Output output = controls.update(input);
        assertEquals(0.5 * OperatorControls.INTAKE_POWER, output.backIntake, EPS);
        assertEquals(OperatorControls.TRANSFER_POWER, output.backTransfers, EPS);
        assertEquals(0, output.frontIntake, EPS);
        assertStopped(controls.update(new OperatorControls.Input()));
    }

    @Test
    public void frontTriggerOverridesToggleAndReleaseResumesReverse() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.frontBumper = true;
        input.backBumper = true;
        controls.update(input);
        input = new OperatorControls.Input();
        input.frontTrigger = 0.7;
        OperatorControls.Output output = controls.update(input);
        assertEquals(0.7 * OperatorControls.INTAKE_POWER1, output.frontIntake, EPS);
        assertEquals(OperatorControls.TRANSFER_POWER, output.frontTransfers, EPS);
        assertBackReverse(output);
        output = controls.update(new OperatorControls.Input());
        assertFrontReverse(output);
        assertBackReverse(output);
    }

    @Test
    public void rearTriggerOverridesToggleAndReleaseResumesReverse() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.backBumper = true;
        controls.update(input);
        input = new OperatorControls.Input();
        input.backTrigger = 0.4;
        OperatorControls.Output output = controls.update(input);
        assertEquals(0.4 * OperatorControls.INTAKE_POWER, output.backIntake, EPS);
        assertEquals(OperatorControls.TRANSFER_POWER, output.backTransfers, EPS);
        assertBackReverse(controls.update(new OperatorControls.Input()));
    }

    @Test
    public void bumperCanToggleDuringTriggerOverrideWithoutChangingHeldDirection() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.frontTrigger = 1;
        controls.update(input);
        input.frontBumper = true;
        assertEquals(OperatorControls.INTAKE_POWER1, controls.update(input).frontIntake, EPS);
        input.frontBumper = false;
        controls.update(input);
        assertFrontReverse(controls.update(new OperatorControls.Input()));

        input.frontBumper = true;
        assertEquals(OperatorControls.INTAKE_POWER1, controls.update(input).frontIntake, EPS);
        assertStopped(controls.update(new OperatorControls.Input()));
    }

    @Test
    public void launcherTogglesTargetRpmOncePerPressAndFeedStopsOnRelease() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.toggleLauncher = true;
        assertEquals(OperatorControls.LAUNCHER_TARGET_RPM, controls.update(input).launcherRpm, EPS);
        input.feed = true;
        OperatorControls.Output feeding = controls.update(input);
        assertEquals(OperatorControls.LAUNCHER_TARGET_RPM, feeding.launcherRpm, EPS);
        assertEquals(OperatorControls.TRANSFER_POWER, feeding.middleTransfer, EPS);
        OperatorControls.Output released = controls.update(new OperatorControls.Input());
        assertEquals(OperatorControls.LAUNCHER_TARGET_RPM, released.launcherRpm, EPS);
        assertEquals(0, released.middleTransfer, EPS);
        input.feed = false;
        assertStopped(controls.update(input));
    }

    @Test
    public void middleTransferRequiresLauncherToBeEnabled() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.feed = true;
        assertEquals(0, controls.update(input).middleTransfer, EPS);
    }

    @Test
    public void stopOverridesInputsAndClearsEveryMotorToggle() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.frontBumper = true;
        input.backBumper = true;
        input.toggleLauncher = true;
        controls.update(input);
        input.frontTrigger = 1;
        input.backTrigger = 1;
        input.feed = true;
        input.deployGates = true;
        input.stopAll = true;
        OperatorControls.Output stopped = controls.update(input);
        assertStopped(stopped);
        assertEquals(OperatorControls.GateCommand.NONE, stopped.gates);

        input.stopAll = false;
        input.frontTrigger = 0;
        input.backTrigger = 0;
        // Buttons still held after Stop cannot re-enable their toggles.
        assertStopped(controls.update(input));
        controls.update(new OperatorControls.Input());
        OperatorControls.Input freshPress = new OperatorControls.Input();
        freshPress.frontBumper = true;
        assertFrontReverse(controls.update(freshPress));
    }

    @Test
    public void frontTriggerOverridesStickButtonsAndReturnsControlOnRelease() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.toggleLauncher = true;
        input.universalTransferForward = true;
        input.frontTrigger = 0.5;

        OperatorControls.Output output = controls.update(input);
        assertEquals(0.5 * OperatorControls.INTAKE_POWER1, output.frontIntake, EPS);
        assertEquals(1, output.frontTransfers, EPS);
        assertEquals(1, output.backMiddleTransfer, EPS);
        assertEquals(-1, output.frontMiddleTransfer, EPS);
        assertEquals(1, output.middleTransfer, EPS);

        input.frontTrigger = 0;
        output = controls.update(input);
        assertEquals(-1, output.backMiddleTransfer, EPS);
        assertEquals(-1, output.frontMiddleTransfer, EPS);

        input.frontTrigger = 0.03; // Below the intake deadband, the stick still wins.
        assertEquals(-1, controls.update(input).backMiddleTransfer, EPS);
    }

    @Test
    public void backTriggerOverridesStickButtonsAndStopStillWins() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.toggleLauncher = true;
        input.backBumper = true;
        input.backTrigger = 0.5;
        input.universalTransferForward = true;

        OperatorControls.Output output = controls.update(input);
        assertEquals(0.5 * OperatorControls.INTAKE_POWER, output.backIntake, EPS);
        assertEquals(1, output.backTransfers, EPS);
        assertEquals(1, output.frontMiddleTransfer, EPS);
        assertEquals(-1, output.backMiddleTransfer, EPS);
        assertEquals(1, output.middleTransfer, EPS);

        input.backTrigger = 0;
        output = controls.update(input);
        assertBackReverse(output); // The bumper latch resumes after trigger release.
        assertEquals(-1, output.frontMiddleTransfer, EPS);

        input.backTrigger = 0.5;
        input.stopAll = true;
        output = controls.update(input);
        assertStopped(output);
        assertEquals(0, output.frontMiddleTransfer, EPS);
        assertEquals(0, output.backMiddleTransfer, EPS);
    }

    @Test
    public void bothTriggersKeepTheirPairsWhenBothStickButtonsArePressedWithLauncherOff() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.frontTrigger = 1;
        input.backTrigger = 1;
        input.universalTransferForward = true;
        input.universalTransferReverse = true;

        OperatorControls.Output output = controls.update(input);
        assertEquals(1, output.frontMiddleTransfer, EPS);
        assertEquals(1, output.backMiddleTransfer, EPS);
        assertEquals(0, output.middleTransfer, EPS);
        assertEquals(0, output.launcherRpm, EPS);
    }

    @Test
    public void gateCommandsOnlyOccurOnButtonEdges() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.deployGates = true;
        assertEquals(OperatorControls.GateCommand.DEPLOY, controls.update(input).gates);
        assertEquals(OperatorControls.GateCommand.NONE, controls.update(input).gates);
        controls.update(new OperatorControls.Input());
        input.deployGates = false;
        input.stowGates = true;
        assertEquals(OperatorControls.GateCommand.STOW, controls.update(input).gates);
    }

    @Test
    public void stowWinsWhenBothGateButtonsArePressed() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.deployGates = true;
        input.stowGates = true;
        assertEquals(OperatorControls.GateCommand.STOW, controls.update(input).gates);
    }

    @Test
    public void buttonsHeldBeforeStartDoNotRunToggleMechanismsOrMoveGates() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.frontBumper = true;
        input.backBumper = true;
        input.toggleLauncher = true;
        input.deployGates = true;
        controls.reset(input);
        OperatorControls.Output output = controls.update(input);
        assertStopped(output);
        assertEquals(OperatorControls.GateCommand.NONE, output.gates);
    }

    @Test
    public void triggerNoiseIsIgnoredAndOverridePowerIsClamped() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.frontTrigger = 0.03;
        input.backTrigger = 2;
        OperatorControls.Output output = controls.update(input);
        assertEquals(0, output.frontIntake, EPS);
        assertEquals(OperatorControls.INTAKE_POWER, output.backIntake, EPS);
        assertEquals(OperatorControls.TRANSFER_POWER, output.backTransfers, EPS);
    }

    @Test
    public void triggerNoiseDoesNotOverrideAnEnabledBumperToggle() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.frontBumper = true;
        input.frontTrigger = 0.03;
        assertFrontReverse(controls.update(input));
    }

    @Test
    public void resetClearsAllLatchedMechanisms() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.frontBumper = true;
        input.backBumper = true;
        input.toggleLauncher = true;
        controls.update(input);
        controls.reset(new OperatorControls.Input());
        assertStopped(controls.update(new OperatorControls.Input()));
    }

    private static void assertFrontReverse(OperatorControls.Output output) {
        assertEquals(-OperatorControls.INTAKE_POWER1, output.frontIntake, EPS);
        assertEquals(-OperatorControls.TRANSFER_POWER, output.frontTransfers, EPS);
    }

    private static void assertBackReverse(OperatorControls.Output output) {
        assertEquals(-OperatorControls.INTAKE_POWER, output.backIntake, EPS);
        assertEquals(-OperatorControls.TRANSFER_POWER, output.backTransfers, EPS);
    }

    private static void assertStopped(OperatorControls.Output output) {
        assertEquals(0, output.frontIntake, EPS);
        assertEquals(0, output.backIntake, EPS);
        assertEquals(0, output.frontTransfers, EPS);
        assertEquals(0, output.backTransfers, EPS);
        assertEquals(0, output.launcherRpm, EPS);
        assertEquals(0, output.middleTransfer, EPS);
    }
}
