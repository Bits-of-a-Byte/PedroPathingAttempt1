package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

/** Actual arrival checks, independent of Pedro's internal completion timeout. */
final class AutoPathCompletion {
    static final double POSITION_TOLERANCE_INCHES = 1.0;
    static final double HEADING_TOLERANCE_RADIANS = Math.toRadians(3);
    static final double MAX_LINEAR_SPEED = 1.0;
    static final double MAX_ANGULAR_SPEED = Math.toRadians(5);

    private AutoPathCompletion() { }

    static boolean reached(Pose actual, Pose target, double linearSpeed, double angularSpeed) {
        if (actual == null || target == null
                || !Double.isFinite(actual.x()) || !Double.isFinite(actual.y())
                || !Double.isFinite(actual.heading())
                || !Double.isFinite(target.x()) || !Double.isFinite(target.y())
                || !Double.isFinite(target.heading())
                || !Double.isFinite(linearSpeed) || !Double.isFinite(angularSpeed)) {
            return false;
        }
        double distance = Math.hypot(target.x() - actual.x(), target.y() - actual.y());
        double angle = target.heading() - actual.heading();
        double headingError = Math.atan2(Math.sin(angle), Math.cos(angle));
        return distance <= POSITION_TOLERANCE_INCHES
                && Math.abs(headingError) <= HEADING_TOLERANCE_RADIANS
                && Math.abs(linearSpeed) <= MAX_LINEAR_SPEED
                && Math.abs(angularSpeed) <= MAX_ANGULAR_SPEED;
    }
}
