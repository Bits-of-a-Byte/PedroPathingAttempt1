package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.Test;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

public class FlowerServoTest {
    private static final double EPS = 1e-8;

    @Test
    public void initAndStartHoldHomeAndIdleKeepsItThere() {
        RecordingServo device = new RecordingServo();
        HardwareMap map = new HardwareMap(null, null) {
            @Override
            public <T> T get(Class<? extends T> type, String name) {
                assertEquals("flower", name);
                assertEquals(Servo.class, type);
                return type.cast(device.proxy);
            }
        };
        FlowerServo flower = new FlowerServo(map);
        device.assertPosition(FlowerServo.HOLD_POSITION);
        flower.start();
        flower.update(false, false, 0);
        flower.update(false, false, 5);
        device.assertPosition(FlowerServo.HOLD_POSITION);
        assertEquals(1, device.positionCommands);
    }

    @Test
    public void heldASweepsRepeatedlyThenReleaseImmediatelyReturnsHome() {
        RecordingServo device = new RecordingServo();
        FlowerServo flower = new FlowerServo(device.proxy);
        flower.start();
        double seconds = FlowerServo.SWEEP_SECONDS;

        flower.update(true, false, 10);
        device.assertPosition(FlowerServo.SWEEP_START_POSITION);
        flower.update(true, false, 10 + 0.5 * seconds);
        device.assertPosition((FlowerServo.SWEEP_START_POSITION + FlowerServo.SWEEP_END_POSITION) / 2);
        flower.update(true, false, 10 + seconds);
        device.assertPosition(FlowerServo.SWEEP_END_POSITION);
        flower.update(true, false, 10 + 2 * seconds);
        device.assertPosition(FlowerServo.SWEEP_START_POSITION);
        flower.update(true, false, 10 + 3 * seconds);
        device.assertPosition(FlowerServo.SWEEP_END_POSITION);
        flower.update(false, false, 10 + 3 * seconds + 0.001);
        device.assertPosition(FlowerServo.HOLD_POSITION);
    }

    @Test
    public void aHeldAtStartCanSweepAndBOverridesUntilRelease() {
        RecordingServo device = new RecordingServo();
        FlowerServo flower = new FlowerServo(device.proxy);
        flower.start();
        flower.update(true, false, 0);
        device.assertPosition(FlowerServo.SWEEP_START_POSITION);

        flower.update(true, true, 0.1);
        device.assertPosition(FlowerServo.HOLD_POSITION);
        flower.update(true, false, 0.2);
        device.assertPosition(FlowerServo.HOLD_POSITION);
        flower.update(false, false, 0.3);
        flower.update(true, false, 0.4);
        device.assertPosition(FlowerServo.SWEEP_START_POSITION);
    }

    /** Records SDK calls without powering or connecting to a real servo. */
    private static final class RecordingServo implements InvocationHandler {
        final Servo proxy = (Servo) Proxy.newProxyInstance(
                Servo.class.getClassLoader(), new Class<?>[]{Servo.class}, this);
        int positionCommands;
        double lastPosition = Double.NaN;

        void assertPosition(double expected) {
            assertEquals(expected, lastPosition, EPS);
        }

        @Override
        public Object invoke(Object receiver, Method method, Object[] args) {
            switch (method.getName()) {
                case "setDirection":
                    return null;
                case "scaleRange":
                    assertEquals(0, (double) args[0], EPS);
                    assertEquals(1, (double) args[1], EPS);
                    return null;
                case "setPosition":
                    lastPosition = (double) args[0];
                    assertTrue(Double.isFinite(lastPosition));
                    assertTrue(lastPosition >= 0 && lastPosition <= 1);
                    positionCommands++;
                    return null;
                case "toString":
                    return "Recording flower servo";
                case "hashCode":
                    return System.identityHashCode(receiver);
                case "equals":
                    return receiver == args[0];
                default:
                    throw new AssertionError("Unexpected servo call: " + method.getName());
            }
        }
    }
}
