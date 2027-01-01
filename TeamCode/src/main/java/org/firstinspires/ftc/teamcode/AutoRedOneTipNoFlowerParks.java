package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.GuardedLocalizer;

/** Follows the red route, operating the launcher and intakes at the end of path 1. */
@Autonomous(name = "Auto_red-1 tip-no_flower-parks", group = "TeamCode")
public class AutoRedOneTipNoFlowerParks extends OpMode {
    private static final double PATH_TIMEOUT_SECONDS = 10.0;
    private static final double AUTO_TIMEOUT_SECONDS = 29.0;

    private final RedOneTipNoFlowerParksPaths route = new RedOneTipNoFlowerParksPaths();
    private RedOneTipNoFlowerParksSequence sequence;
    private Follower follower;
    private OperatorHardware mechanisms;
    private Path[] paths;
    private double pathStartedAt;
    private boolean finished;
    private String status = "Ready";

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(100);
        mechanisms = new OperatorHardware(hardwareMap);
        follower = Constants.create(hardwareMap);
        stopOutputs();
        follower.setPose(route.startPose());
        paths = new Path[] {
                route.path1(), route.path2(), route.path3(),
                route.path4(), route.path5(), route.path6()
        };
        sequence = new RedOneTipNoFlowerParksSequence(paths.length);
        showTelemetry();
    }

    @Override
    public void init_loop() {
        // Localization only: no driving or mechanism movement before START.
        try {
            follower.localizer.update();
            status = "Ready";
        } catch (GuardedLocalizer.Fault fault) {
            status = fault.getMessage() + "; drivetrain stopped";
        }
        showTelemetry();
    }

    @Override
    public void start() {
        resetRuntime();
        finished = false;
        stopOutputs();
        follower.setPose(route.startPose());
        // Deploy both gates before starting the launcher, as with gamepad 2 D-pad down.
        mechanisms.apply(new OperatorControls.Output(
                0, 0, 0, 0, 0, 0, OperatorControls.GateCommand.DEPLOY));
        sequence.start(getRuntime());
        mechanisms.apply(sequence.output());
        status = "Gates deployed; launcher on; waiting 0.5 seconds";
    }

    @Override
    public void loop() {
        if (!finished) {
            double now = getRuntime();
            if (now >= AUTO_TIMEOUT_SECONDS) {
                finish("Auto time limit reached");
            } else if (sequence.stage() == RedOneTipNoFlowerParksSequence.Stage.GATES_SETTLING) {
                // Keep the loop responsive to STOP while the gates settle.
                if (sequence.update(now, false)) {
                    applySequenceStage();
                }
            } else if (sequence.followingPath()
                    && now - pathStartedAt >= PATH_TIMEOUT_SECONDS) {
                finish("Path " + (sequence.pathIndex() + 1) + " timed out");
            } else {
                try {
                    // Keep Pedro updating while following paths and holding the first endpoint.
                    follower.update();
                    boolean reachedPath = sequence.followingPath()
                            && follower.atParametricEnd() && !follower.isBusy()
                            && AutoPathCompletion.reached(follower.pose(),
                            paths[sequence.pathIndex()].endPose(),
                            follower.velocity().toVector2D().magnitude(), follower.velocity().omega);
                    if (sequence.update(getRuntime(), reachedPath)) {
                        applySequenceStage();
                    }
                } catch (GuardedLocalizer.Fault fault) {
                    finish(fault.getMessage());
                }
            }
        }
        showTelemetry();
    }

    private void applySequenceStage() {
        switch (sequence.stage()) {
            case DRIVING_TO_PATH_1:
            case FOLLOWING_REMAINING_PATHS:
                pathStartedAt = getRuntime();
                status = "Following path " + (sequence.pathIndex() + 1);
                follower.follow(paths[sequence.pathIndex()]);
                break;
            case FEEDING_PRELOAD:
                follower.hold(paths[0].endPose(), true);
                status = "Holding path 1; feeding for 1.5 seconds";
                break;
            case RUNNING_REAR_INTAKE:
                status = "Holding path 1; rear intake and transfers for 2 seconds";
                break;
            case RUNNING_FRONT_INTAKE:
                status = "Holding path 1; front intake and transfers for 5 seconds";
                break;
            case FINISHED:
                finish("Parked");
                return;
            default:
                return;
        }
        mechanisms.apply(sequence.output());
    }

    private void finish(String reason) {
        finished = true;
        status = reason;
        stopOutputs();
    }

    @Override
    public void stop() {
        finished = true;
        stopOutputs();
    }

    private void stopOutputs() {
        try {
            if (mechanisms != null) {
                mechanisms.stop();
            }
        } finally {
            if (follower != null) {
                follower.stop();
                follower.drivetrain.stop();
            }
        }
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("Auto", "Auto_red-1 tip-no_flower-parks");
        telemetry.addData("Status", status);
        telemetry.addData("Stage", sequence.stage());
        telemetry.addData("Path", "%d / %d", sequence.pathIndex() + 1, paths.length);
        telemetry.addData("X / Y (in)", "%.2f / %.2f", pose.x(), pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Elapsed (s)", "%.1f", getRuntime());
        if (sequence.stage() == RedOneTipNoFlowerParksSequence.Stage.READY
                || sequence.stage() == RedOneTipNoFlowerParksSequence.Stage.GATES_SETTLING) {
            telemetry.addLine("Start at X 7.7879, Y 31.1588, heading 90 degrees.");
            telemetry.addLine("At START: deploy gates, start launcher, then follow path 1.");
        }
        telemetry.update();
    }
}
