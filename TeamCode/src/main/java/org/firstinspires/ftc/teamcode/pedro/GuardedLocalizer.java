package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Velocity;

import java.util.Map;
import java.util.Objects;

/** Stops the drivetrain before Pedro can use an invalid localization sample. */
public final class GuardedLocalizer implements Localizer {
    private final Localizer delegate;
    private final Runnable stopDrive;
    private MotionState lastValidState = MotionState.zero();

    public GuardedLocalizer(Localizer delegate, Runnable stopDrive) {
        this.delegate = Objects.requireNonNull(delegate);
        this.stopDrive = Objects.requireNonNull(stopDrive);
    }

    @Override
    public void update() {
        try {
            delegate.update();
            MotionState sample = delegate.state();
            if (!valid(sample)) {
                throw new Fault("Invalid localization position or velocity", null);
            }
            lastValidState = sample;
        } catch (RuntimeException exception) {
            Fault fault = exception instanceof Fault ? (Fault) exception
                    : new Fault("Localization update failed", exception);
            try {
                stopDrive.run();
            } catch (RuntimeException stopFailure) {
                fault.addSuppressed(stopFailure);
            }
            throw fault;
        }
    }

    private static boolean valid(MotionState state) {
        if (state == null) {
            return false;
        }
        Pose pose = state.pose();
        Velocity velocity = state.velocity();
        Twist twist = state.twist();
        return pose != null && velocity != null && twist != null
                && Double.isFinite(pose.x()) && Double.isFinite(pose.y())
                && Double.isFinite(pose.heading())
                && Double.isFinite(velocity.vx) && Double.isFinite(velocity.vy)
                && Double.isFinite(velocity.omega)
                && Double.isFinite(twist.vx) && Double.isFinite(twist.vy)
                && Double.isFinite(twist.omega);
    }

    @Override
    public void setPose(Pose pose) {
        if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading())) {
            throw new IllegalArgumentException("Pose must contain finite coordinates and heading");
        }
        delegate.setPose(pose);
        lastValidState = lastValidState.withPose(pose);
    }

    @Override
    public MotionState state() {
        // Keep fault telemetry usable while update() retries the underlying device.
        return lastValidState;
    }

    @Override
    public void reset() {
        delegate.reset();
        lastValidState = MotionState.zero();
    }

    @Override
    public Map<String, Object> debug() {
        return Localizer.super.debug();
    }

    public static final class Fault extends RuntimeException {
        private static final long serialVersionUID = 1L;

        public Fault(String message, Throwable cause) {
            super(message, cause);
        }
    }
}
