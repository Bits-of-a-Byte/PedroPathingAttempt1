package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Drives 16 inches forward from the starting position using Pedro and Pinpoint. */
@Autonomous(name = "4243 Forward 16 Inches", group = "4243")
public class Team4243ForwardAuto extends OpMode {
    private static final double DISTANCE_INCHES = 16.0;
    private static final double TIMEOUT_SECONDS = 10.0;

    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private Path path;
    private boolean finished;
    private String status = "Initializing";

    static Path forwardPath() {
        return Paths.line(Pose.zero(), new Pose(DISTANCE_INCHES, 0, 0)).constant(0);
    }

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(100);
        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
        stopDrive();
        follower.setPose(Pose.zero());
        path = forwardPath();
        status = "Keep still while Pinpoint calibrates";
        showTelemetry();
    }

    @Override
    public void init_loop() {
        try {
            // Update localization without commanding the drive before START.
            follower.localizer.update();
            status = pinpointReady() ? "Ready to drive forward 16 inches"
                    : "Pinpoint is not ready";
        } catch (RuntimeException exception) {
            status = failureMessage(exception);
        }
        showTelemetry();
    }

    @Override
    public void start() {
        resetRuntime();
        finished = false;
        try {
            follower.localizer.update();
            if (!pinpointReady()) {
                finish("Pinpoint is not ready");
            } else {
                // Define forward relative to the direction the robot faces at START.
                follower.setPose(Pose.zero());
                follower.localizer.update();
                if (!pinpointReady()) {
                    finish("Pinpoint is not ready");
                } else {
                    follower.follow(path);
                    status = "Driving forward";
                }
            }
        } catch (RuntimeException exception) {
            finish(failureMessage(exception));
        }
        showTelemetry();
    }

    @Override
    public void loop() {
        if (!finished) {
            if (getRuntime() >= TIMEOUT_SECONDS) {
                finish("Timed out before reaching the target");
            } else {
                try {
                    // Check the sensor before and after Pedro's own localization update.
                    follower.localizer.update();
                    if (!pinpointReady()) {
                        finish("Pinpoint fault");
                    } else {
                        follower.update();
                        if (!pinpointReady()) {
                            finish("Pinpoint fault");
                        } else if (follower.holding()
                                && AutoPathCompletion.reached(follower.pose(), path.endPose(),
                                follower.velocity().toVector2D().magnitude(),
                                follower.velocity().omega)) {
                            finish("Reached the 16-inch target");
                        }
                    }
                } catch (RuntimeException exception) {
                    finish(failureMessage(exception));
                }
            }
        }
        showTelemetry();
    }

    @Override
    public void stop() {
        finished = true;
        stopDrive();
    }

    private boolean pinpointReady() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    private void finish(String reason) {
        finished = true;
        status = reason;
        stopDrive();
    }

    private void stopDrive() {
        if (follower != null) {
            try {
                follower.stop();
            } finally {
                // Stop the motors immediately; follower.stop() only changes its mode.
                follower.drivetrain.stop();
            }
        }
    }

    private String failureMessage(RuntimeException exception) {
        return exception.getClass().getSimpleName() + ": " + exception.getMessage();
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Auto", "4243 Forward 16 Inches");
        telemetry.addData("Status", status);
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("X / Y (in)", "%.2f / %.2f", pose.x(), pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Target X (in)", DISTANCE_INCHES);
        telemetry.addData("Elapsed (s)", "%.1f", getRuntime());
        telemetry.update();
    }
}
