package org.firstinspires.ftc.teamcode;

import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;

public class TeleOpRobotCentricDriveControlsTest {
    private static final double EPS = 1e-9;
    private TeleOpDriveControls controls;

    @Before
    public void setUp() {
        controls = new TeleOpDriveControls(Controller.proportional(1), 0, 0);
        controls.reset(0);
    }

    @Test
    public void translationFollowsRobotAtEveryHeading() {
        double[] headings = { 0, Math.PI / 2, -Math.PI / 2, Math.PI, 0.73 };
        for (double heading : headings) {
            TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
            input.forward = 1;
            DrivePowers powers = update(input, heading, 0);
            assertEquals(1, powers.forward(), EPS);
            assertEquals(0, powers.strafe(), EPS);

            input.forward = 0;
            input.left = 1;
            powers = update(input, heading, 0.1);
            assertEquals(0, powers.forward(), EPS);
            assertEquals(1, powers.strafe(), EPS);
        }
    }

    @Test
    public void slowDiagonalAndManualTurnKeepExistingScaling() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.forward = 1;
        input.left = 1;
        input.turn = 1;
        input.slowTrigger = 1;
        DrivePowers powers = update(input, Math.PI / 2, 0);
        double translation = TeleOpDriveControls.SLOW_SCALE / Math.sqrt(2);
        assertEquals(translation, powers.forward(), EPS);
        assertEquals(translation, powers.strafe(), EPS);
        assertEquals(TeleOpDriveControls.SLOW_SCALE, powers.turn(), EPS);
    }

    @Test
    public void snapKeepsItsFieldTargetWhileTranslationStaysRobotCentric() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.leftHeading = true;
        input.forward = 1;
        TeleOpDriveControls.Command command = controls.update(input, 0.3, 0, 0, 0, false);
        DrivePowers powers = robotCentric(command, 0.3);
        assertEquals(TeleOpDriveControls.Mode.SNAP, command.mode);
        assertEquals(Math.PI / 2, controls.targetHeading(), EPS);
        assertEquals(1, powers.forward(), EPS);
        assertEquals(0, powers.strafe(), EPS);
        assertTrue(powers.turn() > 0);
        assertTrue(powers.turn() <= TeleOpDriveControls.MAX_SNAP_TURN);

        input.leftHeading = false;
        command = controls.update(input, 0.8, 0, 0, 0.1, false);
        powers = robotCentric(command, 0.8);
        assertEquals(TeleOpDriveControls.Mode.SNAP, command.mode);
        assertEquals(1, powers.forward(), EPS);
        assertEquals(0, powers.strafe(), EPS);
    }

    @Test
    public void resettingSnapReferenceDoesNotRotateManualTranslation() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.resetForward = true;
        input.forward = 1;
        DrivePowers powers = update(input, 0.7, 0);
        assertEquals(0.7, controls.fieldForwardHeading(), EPS);
        assertEquals(1, powers.forward(), EPS);
        assertEquals(0, powers.strafe(), EPS);

        input.resetForward = false;
        update(input, 1.2, 0.1);
        input.up = true;
        TeleOpDriveControls.Command command = controls.update(input, 1.2, 0, 0, 0.2, false);
        powers = robotCentric(command, 1.2);
        assertEquals(TeleOpDriveControls.Mode.SNAP, command.mode);
        assertEquals(0.7, controls.targetHeading(), EPS);
        assertEquals(1, powers.forward(), EPS);
        assertEquals(0, powers.strafe(), EPS);
    }

    @Test
    public void manualTurnStillOverridesSnapAndHoldStillEngages() {
        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        input.toggleHold = true;
        TeleOpDriveControls.Command command = controls.update(input, 0.5, 0, 0, 0, false);
        assertTrue(controls.holdEnabled());
        assertEquals(TeleOpDriveControls.Mode.HOLD, command.mode);

        input.toggleHold = false;
        input.leftHeading = true;
        input.forward = 1;
        command = controls.update(input, 0.5, 0, 0, 0.1, false);
        assertEquals(TeleOpDriveControls.Mode.SNAP, command.mode);

        input.leftHeading = false;
        input.turn = -0.5;
        command = controls.update(input, 0.5, 0, 0, 0.2, false);
        DrivePowers powers = robotCentric(command, 0.5);
        assertEquals(TeleOpDriveControls.Mode.MANUAL, command.mode);
        assertEquals(1, powers.forward(), EPS);
        assertEquals(0, powers.strafe(), EPS);
        assertTrue(powers.turn() < 0);
    }

    private DrivePowers update(TeleOpDriveControls.Input input, double heading, double seconds) {
        return robotCentric(controls.update(input, heading, 0, 0, seconds, false), heading);
    }

    private DrivePowers robotCentric(TeleOpDriveControls.Command command, double heading) {
        return TeleOpRobotCentricDrive.robotCentricPowers(command.powers, heading,
                controls.fieldForwardHeading());
    }
}
