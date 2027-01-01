package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class Team20841TeleOpTest {
    private static final double EPSILON = 1e-9;

    @Test
    public void toggleIgnoresAButtonHeldAtStartAndReverseResumesPreviousState() {
        Team20841TeleOp.Toggle toggle = new Team20841TeleOp.Toggle(true);
        toggle.update(true);
        assertFalse(toggle.enabled);
        assertEquals(0.0, toggle.power(false, 0.8), EPSILON);

        toggle.update(false);
        toggle.update(true);
        toggle.update(true);
        assertTrue(toggle.enabled);
        assertEquals(0.8, toggle.power(false, 0.8), EPSILON);
        assertEquals(-0.8, toggle.power(true, 0.8), EPSILON);
        assertEquals(0.8, toggle.power(false, 0.8), EPSILON);

        toggle.update(false);
        toggle.update(true);
        assertFalse(toggle.enabled);
    }

    @Test
    public void launcherUsesConfiguredVelocityAndStopsWithVelocityZero() {
        List<Double> commands = new ArrayList<>();
        DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
                (proxy, method, args) -> {
                    assertEquals("setVelocity", method.getName());
                    commands.add((Double) args[0]);
                    return null;
                });

        Team20841TeleOp.setLauncherEnabled(motor, false);
        Team20841TeleOp.setLauncherEnabled(motor, true);
        Team20841TeleOp.setLauncherEnabled(motor, false);

        assertEquals(3, commands.size());
        assertEquals(0.0, commands.get(0), EPSILON);
        assertEquals(Team20841Settings.LAUNCHER_TARGET_RPM
                        * Team20841Settings.LAUNCHER_TICKS_PER_REV / 60.0,
                commands.get(1), EPSILON);
        assertEquals(0.0, commands.get(2), EPSILON);
    }

    @Test
    public void launcherSignalsAfterSettlingAndAgainAfterSpeedDrops() {
        Team20841TeleOp.LauncherReadyDetector detector =
                new Team20841TeleOp.LauncherReadyDetector();
        double target = Team20841Settings.LAUNCHER_TARGET_RPM;
        double settle = Team20841Settings.READY_SETTLE_SECONDS;
        double middleError = (Team20841Settings.READY_TOLERANCE_RPM
                + Team20841Settings.READY_RELEASE_TOLERANCE_RPM) / 2.0;

        assertFalse(detector.update(true, target, 0.0));
        assertFalse(detector.update(true, target, settle / 2.0));
        assertTrue(detector.update(true, target, settle + 0.01));
        assertTrue(detector.ready);
        assertFalse(detector.update(true, target - middleError, settle + 0.02));
        assertTrue(detector.ready);
        assertFalse(detector.update(true,
                target - Team20841Settings.READY_RELEASE_TOLERANCE_RPM - 1.0, settle + 0.03));
        assertFalse(detector.ready);
        assertFalse(detector.update(true, target, settle + 0.04));
        assertTrue(detector.update(true, target, 2 * settle + 0.05));
        assertFalse(detector.update(false, target, 2 * settle + 0.06));
        assertFalse(detector.ready);
    }
}
