package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.junit.Test;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.assertNotNull;

public class OperatorHardwareTest {
    private static final double EPS = 1e-9;

    @Test
    public void leftCommandRunsFrontIntakeWithSwappedRearServoPair() {
        Fixture fixture = new Fixture(28, 6000);
        fixture.hardware.apply(output(-0.6, 0, -1, 0, 0, 0));

        fixture.assertPower("iF", -0.6);
        fixture.assertPower("maxbt", -1);
        fixture.assertPower("maxmbt", -1);
        fixture.assertPower("iB", 0);
        fixture.assertPower("maxft", 0);
        fixture.assertPower("maxmft", 0);
        assertEquals(DcMotorSimple.Direction.REVERSE, fixture.device("maxmbt").direction);
    }

    @Test
    public void rightCommandRunsRearIntakeWithSwappedFrontServoPair() {
        Fixture fixture = new Fixture(28, 6000);
        fixture.hardware.apply(output(0, 0.5, 0, 1, 0, 0));

        fixture.assertPower("iB", 0.5);
        fixture.assertPower("maxft", 1);
        fixture.assertPower("maxmft", 1);
        fixture.assertPower("iF", 0);
        fixture.assertPower("maxbt", 0);
        fixture.assertPower("maxmbt", 0);
        assertEquals(DcMotorSimple.Direction.REVERSE, fixture.device("maxmft").direction);
    }

    @Test
    public void rightBumperAndTriggerBothUseReversedMaxft() {
        Fixture fixture = new Fixture(28, 6000);
        OperatorControls controls = new OperatorControls();
        controls.reset(new OperatorControls.Input());
        OperatorControls.Input input = new OperatorControls.Input();

        input.backBumper = true;
        fixture.hardware.apply(controls.update(input));
        assertEquals(DcMotorSimple.Direction.REVERSE, fixture.device("maxft").direction);
        fixture.assertPower("maxft", -1);
        fixture.assertPower("maxmft", -1);
        fixture.assertPower("iB", -OperatorControls.INTAKE_POWER);

        input.backBumper = false;
        input.backTrigger = 0.5;
        fixture.hardware.apply(controls.update(input));
        assertEquals(DcMotorSimple.Direction.REVERSE, fixture.device("maxft").direction);
        fixture.assertPower("maxft", 1);
        fixture.assertPower("maxmft", 1);
        fixture.assertPower("iB", 0.5 * OperatorControls.INTAKE_POWER);

        input.backTrigger = 0;
        fixture.hardware.apply(controls.update(input));
        fixture.assertPower("maxft", -1);
        input.stopAll = true;
        fixture.hardware.apply(controls.update(input));
        fixture.assertPower("maxft", 0);
    }

    @Test
    public void leftBumperAndTriggerCommandBothRearTransferServos() {
        Fixture fixture = new Fixture(28, 6000);
        OperatorControls controls = new OperatorControls();
        controls.reset(new OperatorControls.Input());
        OperatorControls.Input input = new OperatorControls.Input();

        input.frontBumper = true;
        fixture.hardware.apply(controls.update(input));
        fixture.assertPower("maxbt", -1);
        fixture.assertPower("maxmbt", -1);
        fixture.assertPower("maxft", 0);
        fixture.assertPower("maxmft", 0);

        input.frontBumper = false;
        input.frontTrigger = 0.5;
        fixture.hardware.apply(controls.update(input));
        fixture.assertPower("maxbt", 1);
        fixture.assertPower("maxmbt", 1);

        input.frontTrigger = 0;
        fixture.hardware.apply(controls.update(input));
        fixture.assertPower("maxbt", -1);
        fixture.assertPower("maxmbt", -1);

        input.stopAll = true;
        fixture.hardware.apply(controls.update(input));
        fixture.assertPower("maxbt", 0);
        fixture.assertPower("maxmbt", 0);
    }

    @Test
    public void triggersKeepTheirPhysicalMiddleTransfersAgainstStickOverride() {
        Fixture fixture = new Fixture(28, 6000);
        OperatorControls controls = new OperatorControls();
        controls.reset(new OperatorControls.Input());
        OperatorControls.Input input = new OperatorControls.Input();
        input.toggleLauncher = true;
        input.frontTrigger = 0.5;
        input.backTrigger = 0.5;
        input.universalTransferForward = true;

        fixture.hardware.apply(controls.update(input));
        fixture.assertPower("iF", 0.5 * OperatorControls.INTAKE_POWER1);
        fixture.assertPower("iB", 0.5 * OperatorControls.INTAKE_POWER);
        fixture.assertPower("maxbt", 1);
        fixture.assertPower("maxmbt", 1);
        fixture.assertPower("maxft", 1);
        fixture.assertPower("maxmft", 1);
        fixture.assertPower("maxmt", 1);
    }

    @Test
    public void launcherUsesEncoderModeAndConverts4000RpmToTicksPerSecond() {
        Fixture fixture = new Fixture(28, 6000);
        fixture.hardware.apply(output(0, 0, 0, 0, 4000, 0));

        Device launcher = fixture.device("oM");
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, launcher.mode);
        assertEquals(4000.0 * 28 / 60, launcher.velocityTarget, EPS);
        assertNotNull(launcher.pidf);
        assertEquals(32767.0 / (6000 * 28.0 / 60), launcher.pidf[3], EPS);
    }

    @Test
    public void lowerConfiguredMaximumDoesNotSilentlyDisableLauncherOrFeed() {
        Fixture fixture = new Fixture(28, 3000);
        fixture.hardware.apply(output(0, 0, 0, 0, 4000, 1));

        assertNotNull(fixture.device("oM").pidf);
        assertEquals(4000.0 * 28 / 60, fixture.device("oM").velocityTarget, EPS);
        fixture.assertPower("maxmt", 1);
    }

    @Test
    public void missingConfiguredScaleIsReplacedByKnownLauncherSpecs() {
        Fixture fixture = new Fixture(0, 6000);
        fixture.hardware.apply(output(0, 0, 0, 0, 100, 1));

        assertNotNull(fixture.device("oM").pidf);
        assertEquals(100.0 * 28 / 60, fixture.device("oM").velocityTarget, EPS);
        fixture.assertPower("maxmt", 1);
    }

    @Test
    public void genericGoBildaProfileIsCorrectedWithoutChangingOtherMotors() {
        Fixture fixture = new Fixture(2786, 60);
        Device launcher = fixture.device("oM");
        assertEquals(28, launcher.motorType.getTicksPerRev(), EPS);
        assertEquals(6000, launcher.motorType.getMaxRPM(), EPS);
        assertEquals(1, launcher.motorType.getGearing(), EPS);
        assertEquals(2800, launcher.motorType.getAchieveableMaxTicksPerSecond(), EPS);
        assertEquals(2786, fixture.device("iF").motorType.getTicksPerRev(), EPS);
        assertEquals(60, fixture.device("iB").motorType.getMaxRPM(), EPS);
        assertEquals(32767.0 / 2800, launcher.pidf[3], EPS);

        // Device counterRoller = fixture.device("counterRoller");
        // assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, counterRoller.mode);
        // assertEquals(DcMotorSimple.Direction.FORWARD, counterRoller.direction);
        // assertEquals(28, counterRoller.motorType.getTicksPerRev(), EPS);
        // assertEquals(6000, counterRoller.motorType.getMaxRPM(), EPS);
        // assertEquals(1, counterRoller.motorType.getGearing(), EPS);
        // assertEquals(2800, counterRoller.motorType.getAchieveableMaxTicksPerSecond(), EPS);
        // assertNotNull(counterRoller.pidf);
        // assertEquals(32767.0 / 2800, counterRoller.pidf[3], EPS);

        for (double rpm : new double[]{100, 2000, 4000}) {
            fixture.hardware.apply(output(0, 0, 0, 0, rpm, 0));
            assertEquals(rpm * 28.0 / 60, launcher.velocityTarget, EPS);
            // assertEquals(4000.0 * 28 / 60, counterRoller.velocityTarget, EPS);
        }
        fixture.hardware.apply(output(0, 0, 0, 0, 0, 0));
        assertEquals(0, launcher.velocityTarget, EPS);
        // assertEquals(0, counterRoller.velocityTarget, EPS);
    }

    @Test
    public void gamepadLauncherToggleUsesConfiguredRpmWithGenericGoBildaProfile() {
        Fixture fixture = new Fixture(2786, 60);
        OperatorControls controls = new OperatorControls();
        controls.reset(new OperatorControls.Input());
        OperatorControls.Input input = new OperatorControls.Input();
        input.toggleLauncher = true;
        fixture.hardware.apply(controls.update(input));
        assertEquals(OperatorControls.LAUNCHER_TARGET_RPM * 28 / 60,
                fixture.device("oM").velocityTarget, EPS);

        input.toggleLauncher = false;
        controls.update(input);
        input.stopAll = true;
        fixture.hardware.apply(controls.update(input));
        assertEquals(0, fixture.device("oM").velocityTarget, EPS);
    }

    // @Test
    // public void counterRollerFollowsLauncherToggleFeedAndStop() {
        // Fixture fixture = new Fixture(2786, 60);
        // OperatorControls controls = new OperatorControls();
        // controls.reset(new OperatorControls.Input());
        // OperatorControls.Input input = new OperatorControls.Input();
        // assertEquals(0, fixture.device("counterRoller").velocityTarget, EPS);

        // input.toggleLauncher = true;
        // fixture.hardware.apply(controls.update(input));
        // assertEquals(2800.0 * 28 / 60, fixture.device("oM").velocityTarget, EPS);
        // assertEquals(4000.0 * 28 / 60, fixture.device("counterRoller").velocityTarget, EPS);
        // input.feed = true;
        // fixture.hardware.apply(controls.update(input)); // Holding Y does not toggle either motor again.
        // assertEquals(4000.0 * 28 / 60, fixture.device("counterRoller").velocityTarget, EPS);
        // fixture.assertPower("maxmt", 1);

        // input.toggleLauncher = false;
        // fixture.hardware.apply(controls.update(input));
        // input.toggleLauncher = true;
        // fixture.hardware.apply(controls.update(input));
        // assertEquals(0, fixture.device("oM").velocityTarget, EPS);
        // assertEquals(0, fixture.device("counterRoller").velocityTarget, EPS);
        // fixture.assertPower("maxmt", 0);

        // input.toggleLauncher = false;
        // fixture.hardware.apply(controls.update(input));
        // input.toggleLauncher = true;
        // fixture.hardware.apply(controls.update(input));
        // assertEquals(4000.0 * 28 / 60, fixture.device("counterRoller").velocityTarget, EPS);
        // input.stopAll = true;
        // fixture.hardware.apply(controls.update(input));
        // assertEquals(0, fixture.device("oM").velocityTarget, EPS);
        // assertEquals(0, fixture.device("counterRoller").velocityTarget, EPS);
        // input.stopAll = false;
        // fixture.hardware.apply(controls.update(input)); // Held Y remains disarmed after Stop.
        // assertEquals(0, fixture.device("counterRoller").velocityTarget, EPS);
    // }

    // @Test
    // public void autonomousLauncherCommandsAlsoControlCounterRoller() {
        // Fixture fixture = new Fixture(28, 6000);
        // RedOneTipNoFlowerParksSequence sequence = new RedOneTipNoFlowerParksSequence(2);
        // fixture.hardware.apply(sequence.output());
        // assertEquals(0, fixture.device("counterRoller").velocityTarget, EPS);

        // sequence.start(0);
        // fixture.hardware.apply(sequence.output());
        // assertEquals(2800.0 * 28 / 60, fixture.device("oM").velocityTarget, EPS);
        // assertEquals(4000.0 * 28 / 60, fixture.device("counterRoller").velocityTarget, EPS);
        // sequence.update(0.5, false);
        // sequence.update(1, true);
        // sequence.update(2.5, false);
        // sequence.update(4.5, false);
        // sequence.update(9.5, false);
        // fixture.hardware.apply(sequence.output());
        // assertEquals(0, fixture.device("oM").velocityTarget, EPS);
        // assertEquals(0, fixture.device("counterRoller").velocityTarget, EPS);
    // }

    @Test
    public void lowRpmTargetDoesNotRumbleWhileStoppedOrFarFromTarget() {
        Fixture fixture = new Fixture(2786, 60);
        fixture.hardware.apply(output(0, 0, 0, 0, 100, 0));
        assertFalse(fixture.hardware.consumeLauncherReadyNotification());
        fixture.device("oM").measuredVelocity = 50 * 28.0 / 60;
        assertFalse(fixture.hardware.consumeLauncherReadyNotification());
        fixture.device("oM").measuredVelocity = 100 * 28.0 / 60;
        // assertFalse(fixture.hardware.consumeLauncherReadyNotification());
        // fixture.device("counterRoller").measuredVelocity = 4000 * 28.0 / 60;
        assertTrue(fixture.hardware.consumeLauncherReadyNotification());
    }

    @Test
    public void launcherOffCommandStopsAnExistingVelocityRequest() {
        Fixture fixture = new Fixture(28, 6000);
        fixture.hardware.apply(output(0, 0, 0, 0, 4000, 1));
        fixture.hardware.apply(output(0, 0, 0, 0, 0, 0));

        assertEquals(0, fixture.device("oM").velocityTarget, EPS);
        // assertEquals(0, fixture.device("counterRoller").velocityTarget, EPS);
        assertEquals("setVelocity", fixture.device("oM").lastMotorMethod);
        // assertEquals("setVelocity", fixture.device("counterRoller").lastMotorMethod);
        fixture.assertPower("maxmt", 0);
    }

    @Test
    public void stopStopsEveryMotorAndContinuousServo() {
        Fixture fixture = new Fixture(28, 6000);
        fixture.hardware.apply(output(1, -1, 1, -1, 4000, 1));
        fixture.hardware.stop();

        for (String name : new String[]{"iF", "iB", "oM", /* "counterRoller", */ "maxft", "maxmft",
                "maxbt", "maxmbt", "maxmt"}) {
            fixture.assertPower(name, 0);
        }
        assertEquals(0, fixture.device("oM").velocityTarget, EPS);
        // assertEquals(0, fixture.device("counterRoller").velocityTarget, EPS);
        assertEquals("setVelocity", fixture.device("oM").lastMotorMethod);
        // assertEquals("setVelocity", fixture.device("counterRoller").lastMotorMethod);
    }

    @Test
    public void readyNotificationUsesEncoderSpeedAndOnlyFiresOncePerActivation() {
        Fixture fixture = new Fixture(28, 6000);
        fixture.hardware.apply(output(0, 0, 0, 0, 4000, 0));
        assertFalse(fixture.hardware.consumeLauncherReadyNotification());

        fixture.device("oM").measuredVelocity = 3800 * 28.0 / 60;
        assertFalse(fixture.hardware.consumeLauncherReadyNotification());
        fixture.device("oM").measuredVelocity = 4000 * 28.0 / 60;
        // assertFalse(fixture.hardware.consumeLauncherReadyNotification());
        // fixture.device("counterRoller").measuredVelocity = 3900 * 28.0 / 60;
        assertTrue(fixture.hardware.consumeLauncherReadyNotification());

        fixture.hardware.apply(output(0, 0, 0, 0, 4000, 0));
        assertFalse(fixture.hardware.consumeLauncherReadyNotification());
        fixture.device("oM").measuredVelocity = 3000 * 28.0 / 60;
        assertFalse(fixture.hardware.consumeLauncherReadyNotification());
        fixture.device("oM").measuredVelocity = 4000 * 28.0 / 60;
        assertFalse(fixture.hardware.consumeLauncherReadyNotification());

        fixture.hardware.apply(output(0, 0, 0, 0, 0, 0));
        assertFalse(fixture.hardware.consumeLauncherReadyNotification());
        fixture.hardware.apply(output(0, 0, 0, 0, 4000, 0));
        assertTrue(fixture.hardware.consumeLauncherReadyNotification());
    }

    @Test
    public void coastingOrSwitchedOffLauncherCannotTriggerReadyNotification() {
        Fixture coasting = new Fixture(28, 6000);
        coasting.device("oM").measuredVelocity = 4000 * 28.0 / 60;
        assertFalse(coasting.hardware.consumeLauncherReadyNotification());

        coasting.hardware.apply(output(0, 0, 0, 0, 4000, 0));
        coasting.hardware.apply(output(0, 0, 0, 0, 0, 0));
        assertFalse(coasting.hardware.consumeLauncherReadyNotification());
    }

    @Test
    public void invalidReverseAndOutOfRangeSpeedCannotTriggerReadyNotification() {
        Fixture fixture = new Fixture(28, 6000);
        fixture.hardware.apply(output(0, 0, 0, 0, 4000, 0));
        // fixture.device("counterRoller").measuredVelocity = 4000 * 28.0 / 60;
        for (double ticksPerSecond : new double[]{Double.NaN, Double.POSITIVE_INFINITY,
                -4000 * 28.0 / 60, 4200 * 28.0 / 60}) {
            fixture.device("oM").measuredVelocity = ticksPerSecond;
            assertFalse(fixture.hardware.consumeLauncherReadyNotification());
        }
        fixture.device("oM").measuredVelocity = 3950 * 28.0 / 60;
        assertTrue(fixture.hardware.consumeLauncherReadyNotification());
    }

    @Test
    public void stopRearmsLauncherReadyNotificationForNextRun() {
        Fixture fixture = new Fixture(28, 6000);
        fixture.hardware.apply(output(0, 0, 0, 0, 4000, 0));
        fixture.device("oM").measuredVelocity = 4000 * 28.0 / 60;
        // fixture.device("counterRoller").measuredVelocity = 4000 * 28.0 / 60;
        assertTrue(fixture.hardware.consumeLauncherReadyNotification());

        fixture.hardware.stop();
        assertFalse(fixture.hardware.consumeLauncherReadyNotification());
        fixture.hardware.apply(output(0, 0, 0, 0, 4000, 0));
        assertTrue(fixture.hardware.consumeLauncherReadyNotification());
    }

    @Test
    public void gateDeployIsAppliedImmediatelyAlongsideMotorCommands() {
        Fixture fixture = new Fixture(28, 6000);
        assertTrue(Double.isNaN(fixture.device("minigf").position));
        assertTrue(Double.isNaN(fixture.device("minigb").position));
        fixture.hardware.apply(new OperatorControls.Output(
                1, 0, 1, 0, 0, 0, OperatorControls.GateCommand.DEPLOY));

        assertEquals(0.75, fixture.device("minigf").position, EPS);
        assertEquals(0.75, fixture.device("minigb").position, EPS);
        fixture.assertPower("iF", 1);
        fixture.assertPower("maxbt", 1);
        fixture.assertPower("maxmbt", 1);
    }

    private static OperatorControls.Output output(double frontIntake, double rearIntake,
            double frontTransfers, double rearTransfers, double rpm, double feed) {
        return new OperatorControls.Output(frontIntake, rearIntake, frontTransfers,
                rearTransfers, rpm, feed, OperatorControls.GateCommand.NONE);
    }

    /** Records hardware requests without connecting to a hub or powering a mechanism. */
    private static final class Fixture {
        private final Map<String, Device> devices = new HashMap<>();
        final OperatorHardware hardware;

        Fixture(double ticksPerRev, double maximumRpm) {
            MotorConfigurationType motorType = new MotorConfigurationType();
            motorType.setTicksPerRev(ticksPerRev);
            motorType.setMaxRPM(maximumRpm);
            add("iF", DcMotor.class, motorType);
            add("iB", DcMotor.class, motorType);
            add("oM", DcMotorEx.class, motorType);
            // add("counterRoller", DcMotorEx.class, motorType);
            for (String name : new String[]{"maxft", "maxmft", "maxbt", "maxmbt", "maxmt"}) {
                add(name, CRServo.class, motorType);
            }
            add("minigf", Servo.class, motorType);
            add("minigb", Servo.class, motorType);
            HardwareMap map = new HardwareMap(null, null) {
                @Override
                public <T> T get(Class<? extends T> type, String name) {
                    return type.cast(device(name).proxy);
                }
            };
            hardware = new OperatorHardware(map);
        }

        private void add(String name, Class<?> type, MotorConfigurationType motorType) {
            devices.put(name, new Device(type, motorType));
        }

        Device device(String name) {
            Device device = devices.get(name);
            assertNotNull("Unknown hardware name: " + name, device);
            return device;
        }

        void assertPower(String name, double expected) {
            assertEquals(name, expected, device(name).power, EPS);
        }
    }

    private static final class Device implements InvocationHandler {
        final Object proxy;
        MotorConfigurationType motorType;
        double power;
        double velocityTarget;
        double measuredVelocity;
        double position = Double.NaN;
        double[] pidf;
        String lastMotorMethod;
        DcMotor.RunMode mode = DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;

        Device(Class<?> type, MotorConfigurationType motorType) {
            this.motorType = motorType;
            proxy = Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, this);
        }

        @Override
        public Object invoke(Object receiver, Method method, Object[] args) {
            switch (method.getName()) {
                case "setPower":
                    lastMotorMethod = "setPower";
                    power = (double) args[0];
                    if (power == 0) {
                        velocityTarget = 0;
                    }
                    return null;
                case "setVelocity":
                    lastMotorMethod = "setVelocity";
                    velocityTarget = (double) args[0];
                    return null;
                case "getVelocity":
                    return measuredVelocity;
                case "setPosition":
                    position = (double) args[0];
                    return null;
                case "setDirection":
                    direction = (DcMotorSimple.Direction) args[0];
                    return null;
                case "setMode":
                    mode = (DcMotor.RunMode) args[0];
                    return null;
                case "setZeroPowerBehavior":
                    return null;
                case "getMotorType":
                    return motorType;
                case "setMotorType":
                    motorType = (MotorConfigurationType) args[0];
                    return null;
                case "setVelocityPIDFCoefficients":
                    pidf = new double[]{(double) args[0], (double) args[1],
                            (double) args[2], (double) args[3]};
                    return null;
                case "toString":
                    return "Recording hardware device";
                case "hashCode":
                    return System.identityHashCode(receiver);
                case "equals":
                    return receiver == args[0];
                default:
                    throw new AssertionError("Unexpected hardware call: " + method.getName());
            }
        }
    }
}
