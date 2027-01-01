package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.pedro.GuardedLocalizer;
import org.junit.Test;

import java.util.Collections;
import java.util.Map;

import static org.junit.Assert.*;

public class GuardedLocalizerTest {
    @Test
    public void freshBadSampleStopsPreviouslyPoweredDriveBeforeFollowerCanCommandAgain() {
        FakeLocalizer sensor = new FakeLocalizer();
        FakeDrivetrain drive = new FakeDrivetrain();
        GuardedLocalizer guard = new GuardedLocalizer(sensor, drive::stop);
        Follower follower = new Follower(guard, drive, null);
        follower.manual(new DrivePowers(1, 0, 0));
        follower.update(0.02);
        assertEquals(1, drive.driveCalls);
        assertEquals(1, drive.powers.forward(), 0);

        sensor.sample = MotionState.ofVelocity(new Pose(Double.NaN, 0, 0), Velocity.zero());
        assertThrows(GuardedLocalizer.Fault.class, () -> follower.update(0.02));
        assertEquals(1, drive.driveCalls);
        assertEquals(1, drive.stopCalls);
        assertEquals(0, drive.powers.forward(), 0);
        assertEquals(0, drive.powers.strafe(), 0);
        assertEquals(0, drive.powers.turn(), 0);
    }

    @Test
    public void nonFinitePoseVelocityAndBodyTwistSamplesAreRejected() {
        FakeLocalizer sensor = new FakeLocalizer();
        FakeDrivetrain drive = new FakeDrivetrain();
        GuardedLocalizer guard = new GuardedLocalizer(sensor, drive::stop);
        MotionState[] invalid = {
                MotionState.ofVelocity(new Pose(Double.NaN, 0, 0), Velocity.zero()),
                MotionState.ofVelocity(new Pose(0, Double.POSITIVE_INFINITY, 0), Velocity.zero()),
                MotionState.ofVelocity(new Pose(0, 0, Double.NaN), Velocity.zero()),
                MotionState.ofVelocity(Pose.zero(), new Velocity(Double.NaN, 0, 0)),
                MotionState.ofVelocity(Pose.zero(), new Velocity(0, Double.NEGATIVE_INFINITY, 0)),
                MotionState.ofVelocity(Pose.zero(), new Velocity(0, 0, Double.NaN)),
                MotionState.ofTwist(Pose.zero(), new Twist(Double.NaN, 0, 0)),
                MotionState.ofTwist(Pose.zero(), new Twist(0, Double.POSITIVE_INFINITY, 0)),
                MotionState.ofTwist(Pose.zero(), new Twist(0, 0, Double.NaN)),
                null
        };
        for (MotionState sample : invalid) {
            sensor.sample = sample;
            assertThrows(GuardedLocalizer.Fault.class, guard::update);
        }
        assertEquals(invalid.length, drive.stopCalls);
    }

    @Test
    public void sensorReadExceptionStopsDriveAndKeepsOriginalCause() {
        FakeLocalizer sensor = new FakeLocalizer();
        FakeDrivetrain drive = new FakeDrivetrain();
        GuardedLocalizer guard = new GuardedLocalizer(sensor, drive::stop);
        sensor.failure = new IllegalStateException("I2C read failed");
        GuardedLocalizer.Fault fault = assertThrows(GuardedLocalizer.Fault.class, guard::update);
        assertSame(sensor.failure, fault.getCause());
        assertEquals(1, drive.stopCalls);
    }

    @Test
    public void lastValidReadingRemainsAvailableForTelemetryAfterFailedRead() {
        FakeLocalizer sensor = new FakeLocalizer();
        GuardedLocalizer guard = new GuardedLocalizer(sensor, () -> { });
        sensor.sample = MotionState.ofVelocity(new Pose(3, 4, 0.5), new Velocity(1, 2, 0.1));
        guard.update();
        sensor.sample = null;
        assertThrows(GuardedLocalizer.Fault.class, guard::update);
        assertEquals(3, guard.pose().x(), 0);
        assertEquals(4, guard.pose().y(), 0);
        assertEquals(2, guard.velocity().vy, 0);
        assertNotNull(guard.debug());
    }

    @Test
    public void poseChangesAndResetUpdateTheValidatedSnapshot() {
        FakeLocalizer sensor = new FakeLocalizer();
        GuardedLocalizer guard = new GuardedLocalizer(sensor, () -> { });
        guard.setPose(new Pose(3, 4, 0.5));
        assertEquals(3, guard.pose().x(), 0);
        assertEquals(0.5, guard.pose().heading(), 0);
        guard.reset();
        assertEquals(0, guard.pose().x(), 0);
        assertEquals(0, guard.pose().heading(), 0);
    }

    @Test
    public void localizationCanRecoverWhenValidReadingsResume() {
        FakeLocalizer sensor = new FakeLocalizer();
        FakeDrivetrain drive = new FakeDrivetrain();
        GuardedLocalizer guard = new GuardedLocalizer(sensor, drive::stop);
        sensor.sample = null;
        assertThrows(GuardedLocalizer.Fault.class, guard::update);

        sensor.sample = MotionState.ofVelocity(new Pose(3, 4, 0.5), new Velocity(1, 2, 0.1));
        guard.update();
        assertEquals(3, guard.pose().x(), 0);
        assertEquals(2, guard.velocity().vy, 0);
        assertEquals(1, drive.stopCalls);
    }

    @Test
    public void stopFailureDoesNotHideLocalizationFailure() {
        FakeLocalizer sensor = new FakeLocalizer();
        sensor.failure = new IllegalStateException("I2C read failed");
        IllegalStateException stopFailure = new IllegalStateException("Stop failed");
        GuardedLocalizer guard = new GuardedLocalizer(sensor, () -> { throw stopFailure; });
        GuardedLocalizer.Fault fault = assertThrows(GuardedLocalizer.Fault.class, guard::update);
        assertSame(sensor.failure, fault.getCause());
        assertArrayEquals(new Throwable[] { stopFailure }, fault.getSuppressed());
    }

    private static final class FakeLocalizer implements Localizer {
        MotionState sample = MotionState.zero();
        RuntimeException failure;

        @Override
        public void setPose(Pose pose) {
            sample = sample.withPose(pose);
        }

        @Override
        public MotionState state() {
            return sample;
        }

        @Override
        public void update() {
            if (failure != null) {
                throw failure;
            }
        }

        @Override
        public void reset() {
            sample = MotionState.zero();
        }
    }

    private static final class FakeDrivetrain implements Drivetrain {
        DrivePowers powers = DrivePowers.zero();
        int driveCalls;
        int stopCalls;

        @Override
        public void drive(DrivePowers powers, boolean manual) {
            this.powers = powers;
            driveCalls++;
        }

        @Override
        public double maxScaling(DrivePowers current, DrivePowers delta) {
            return 1;
        }

        @Override
        public void stop() {
            powers = DrivePowers.zero();
            stopCalls++;
        }

        @Override
        public void stop(boolean brake) {
            stop();
        }

        @Override
        public Map<String, Object> debug() {
            return Collections.emptyMap();
        }

        @Override
        public double interpolateVelocity(double xRadius, double yRadius, double theta) {
            return Math.max(xRadius, yRadius);
        }
    }
}
