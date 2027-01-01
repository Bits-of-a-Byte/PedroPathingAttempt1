package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class Team12399TeleOpTest {
    private static final double EPSILON = 1e-9;
    private static final double TARGET_RPM = Team12399TeleOp.LAUNCHER_TARGET_RPM;

    @Test
    public void toggleChangesOnlyOnNewPressAndIgnoresAButtonHeldAtStart() {
        Team12399TeleOp.Toggle toggle = new Team12399TeleOp.Toggle(true);
        toggle.update(true);
        assertFalse(toggle.enabled);

        toggle.update(false);
        toggle.update(true);
        assertTrue(toggle.enabled);
        toggle.update(true);
        assertTrue(toggle.enabled);

        toggle.update(false);
        toggle.update(true);
        assertFalse(toggle.enabled);
    }

    @Test
    public void reverseHoldOverridesAndThenRestoresThePreviousToggleState() {
        Team12399TeleOp.Toggle toggle = new Team12399TeleOp.Toggle(false);
        assertEquals(0.0, toggle.power(false, 0.8), EPSILON);
        assertEquals(-0.8, toggle.power(true, 0.8), EPSILON);
        assertEquals(0.0, toggle.power(false, 0.8), EPSILON);

        toggle.update(true);
        assertEquals(0.8, toggle.power(false, 0.8), EPSILON);
        assertEquals(-0.8, toggle.power(true, 0.8), EPSILON);
        assertEquals(0.8, toggle.power(false, 0.8), EPSILON);
    }

    @Test
    public void launcherUsesVelocityForBothRunningAndStopping() {
        List<Double> commands = new ArrayList<>();
        DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
                (proxy, method, args) -> {
                    assertEquals("setVelocity", method.getName());
                    commands.add((Double) args[0]);
                    return null;
                });

        Team12399TeleOp.setLauncherEnabled(motor, false);
        Team12399TeleOp.setLauncherEnabled(motor, true);
        Team12399TeleOp.setLauncherEnabled(motor, false);

        assertEquals(3, commands.size());
        assertEquals(0.0, commands.get(0), EPSILON);
        assertEquals(TARGET_RPM * 28.0 / 60.0, commands.get(1), EPSILON);
        assertEquals(0.0, commands.get(2), EPSILON);
    }

    @Test
    public void launcherRumblesAfterStableSpeedAndCanSignalAgainAfterDroppingSpeed() {
        Team12399TeleOp.LauncherReadyDetector detector =
                new Team12399TeleOp.LauncherReadyDetector();
        assertFalse(detector.update(true, TARGET_RPM, 0.0));
        assertFalse(detector.update(true, TARGET_RPM, 0.19));
        assertTrue(detector.update(true, TARGET_RPM, 0.21));
        assertTrue(detector.ready);
        assertFalse(detector.update(true, TARGET_RPM - 150, 0.3));
        assertTrue(detector.ready);
        assertFalse(detector.update(true, TARGET_RPM - 200, 0.4));
        assertFalse(detector.ready);
        assertFalse(detector.update(true, TARGET_RPM, 0.5));
        assertTrue(detector.update(true, TARGET_RPM, 0.71));
    }

    @Test
    public void launcherDoesNotSignalWhileOffOrBeforeSpeedSettles() {
        Team12399TeleOp.LauncherReadyDetector detector =
                new Team12399TeleOp.LauncherReadyDetector();
        assertFalse(detector.update(false, TARGET_RPM, 0.0));
        assertFalse(detector.update(true, TARGET_RPM, 1.0));
        assertFalse(detector.update(true, TARGET_RPM - 500, 1.1));
        assertFalse(detector.update(true, TARGET_RPM, 1.2));
        assertFalse(detector.update(true, TARGET_RPM, 1.35));
        assertTrue(detector.update(true, TARGET_RPM, 1.41));
        assertFalse(detector.update(false, TARGET_RPM, 1.5));
        assertFalse(detector.ready);
    }
}
