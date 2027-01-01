package org.firstinspires.ftc.teamcode;

import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

/** Gamepad decisions and drive math, independent of the hardware and OpMode lifecycle. */
final class TeleOpDriveControls {
    static final double DEADBAND = 0.05;
    static final double SLOW_SCALE = 0.35;
    static final double MAX_SNAP_TURN = 0.45;
    static final double SNAP_TIMEOUT_SECONDS = 4.0;
    private static final double HEADING_TOLERANCE = Math.toRadians(2);
    private static final double STOPPED_ANGULAR_SPEED = Math.toRadians(5);
    private static final double STOPPED_LINEAR_SPEED = 0.5;
    private static final int HOLD_BUTTON = 1;
    private static final int RESET_BUTTON = 2;
    private static final int UP_BUTTON = 4;
    private static final int LEFT_BUTTON = 8;
    private static final int DOWN_BUTTON = 16;
    private static final int RIGHT_BUTTON = 32;

    enum Mode { MANUAL, SNAP, HOLD, SETTLING }

    static final class Input {
        // Positive inputs mean forward, left, and counterclockwise.
        double forward, left, turn, slowTrigger;
        boolean toggleHold, cancel, resetForward;
        boolean up, leftHeading, down, rightHeading;
    }

    static final class Command {
        final DrivePowers powers;
        final Mode mode;
        final double speedScale;

        Command(DrivePowers powers, Mode mode, double speedScale) {
            this.powers = powers;
            this.mode = mode;
            this.speedScale = speedScale;
        }
    }

    private final Controller headingFeedback;
    private final double headingLinear;
    private final double headingQuadratic;
    private int previousButtons;
    private boolean holdEnabled;
    private boolean snapping;
    private boolean snapTimedOut;
    private double fieldForwardHeading;
    private double targetHeading;
    private double snapStartedAt;

    TeleOpDriveControls(Controller headingFeedback, double headingLinear, double headingQuadratic) {
        this.headingFeedback = headingFeedback;
        this.headingLinear = headingLinear;
        this.headingQuadratic = headingQuadratic;
    }

    void reset(double heading) {
        reset(heading, new Input());
    }

    void reset(double heading, Input heldInput) {
        fieldForwardHeading = heading;
        previousButtons = buttonMask(heldInput);
        disableAssists();
        snapTimedOut = false;
        headingFeedback.reset();
    }

    void disableAssists() {
        holdEnabled = false;
        snapping = false;
    }

    Command update(Input input, double heading, double linearSpeed, double angularSpeed,
                   double nowSeconds, boolean alreadyHolding) {
        int buttons = buttonMask(input);
        int pressed = buttons & ~previousButtons;
        previousButtons = buttons;

        if (input.cancel) {
            disableAssists();
            snapTimedOut = false;
        } else {
            if ((pressed & HOLD_BUTTON) != 0) {
                holdEnabled = !holdEnabled;
            }
            if ((pressed & RESET_BUTTON) != 0) {
                fieldForwardHeading = heading;
                snapping = false;
                snapTimedOut = false;
            } else if ((pressed & UP_BUTTON) != 0) {
                snapTo(fieldForwardHeading, nowSeconds);
            } else if ((pressed & LEFT_BUTTON) != 0) {
                snapTo(fieldForwardHeading + Math.PI / 2, nowSeconds);
            } else if ((pressed & DOWN_BUTTON) != 0) {
                snapTo(fieldForwardHeading + Math.PI, nowSeconds);
            } else if ((pressed & RIGHT_BUTTON) != 0) {
                snapTo(fieldForwardHeading - Math.PI / 2, nowSeconds);
            }
        }

        double forward = deadband(input.forward);
        double left = deadband(input.left);
        double manualTurn = deadband(input.turn);
        boolean driverInput = forward != 0 || left != 0 || manualTurn != 0;
        if (manualTurn != 0) {
            snapping = false; // The driver's rotation command always overrides a snap.
        }

        double scale = 1.0 - (1.0 - SLOW_SCALE) * clip(input.slowTrigger, 0, 1);
        double magnitude = Math.max(1, Math.hypot(forward, left));
        DrivePowers powers = ManualDrive.fieldCentric(
                forward / magnitude * scale, left / magnitude * scale, manualTurn * scale,
                heading - fieldForwardHeading);

        if (snapping) {
            double error = normalize(targetHeading - heading);
            if (Math.abs(error) <= HEADING_TOLERANCE
                    && Math.abs(angularSpeed) <= STOPPED_ANGULAR_SPEED) {
                snapping = false;
            } else if (nowSeconds - snapStartedAt >= SNAP_TIMEOUT_SECONDS) {
                snapping = false;
                snapTimedOut = true;
            } else {
                // Use the measured Foresight braking model to avoid overshooting the heading.
                double brakeAngle = headingLinear * angularSpeed
                        + headingQuadratic * angularSpeed * Math.abs(angularSpeed);
                double turn = clip(headingFeedback.calculate(0, error - brakeAngle),
                        -MAX_SNAP_TURN, MAX_SNAP_TURN) * scale;
                return new Command(new DrivePowers(powers.forward(), powers.strafe(), turn),
                        Mode.SNAP, scale);
            }
        }

        if (holdEnabled && !driverInput) {
            if (alreadyHolding || (linearSpeed <= STOPPED_LINEAR_SPEED
                    && Math.abs(angularSpeed) <= STOPPED_ANGULAR_SPEED)) {
                return new Command(DrivePowers.zero(), Mode.HOLD, scale);
            }
            return new Command(powers, Mode.SETTLING, scale);
        }
        return new Command(powers, Mode.MANUAL, scale);
    }

    boolean holdEnabled() { return holdEnabled; }
    boolean snapTimedOut() { return snapTimedOut; }
    double targetHeading() { return targetHeading; }
    double fieldForwardHeading() { return fieldForwardHeading; }

    private static int buttonMask(Input input) {
        return (input.toggleHold ? HOLD_BUTTON : 0)
                | (input.resetForward ? RESET_BUTTON : 0)
                | (input.up ? UP_BUTTON : 0)
                | (input.leftHeading ? LEFT_BUTTON : 0)
                | (input.down ? DOWN_BUTTON : 0)
                | (input.rightHeading ? RIGHT_BUTTON : 0);
    }

    private void snapTo(double heading, double nowSeconds) {
        targetHeading = normalize(heading);
        snapStartedAt = nowSeconds;
        snapping = true;
        snapTimedOut = false;
        headingFeedback.reset();
    }

    private static double deadband(double value) {
        return Math.abs(value) <= DEADBAND ? 0
                : Math.copySign((Math.abs(value) - DEADBAND) / (1 - DEADBAND), value);
    }

    private static double normalize(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
