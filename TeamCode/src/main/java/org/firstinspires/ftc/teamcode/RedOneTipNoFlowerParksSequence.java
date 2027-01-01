package org.firstinspires.ftc.teamcode;

/** Route progression and the timed mechanism commands at the end of path 1. */
final class RedOneTipNoFlowerParksSequence {
    private static final double GATE_SETTLE_SECONDS = 0.5;
    private static final double PRELOAD_FEED_SECONDS = 1.5;
    private static final double REAR_INTAKE_SECONDS = 2.0;
    private static final double FRONT_INTAKE_SECONDS = 5.0;

    enum Stage {
        READY, GATES_SETTLING, DRIVING_TO_PATH_1, FEEDING_PRELOAD,
        RUNNING_REAR_INTAKE, RUNNING_FRONT_INTAKE, FOLLOWING_REMAINING_PATHS, FINISHED
    }

    private final int pathCount;
    private Stage stage = Stage.READY;
    private int pathIndex = -1;
    private double stageStartedAt;

    RedOneTipNoFlowerParksSequence(int pathCount) {
        if (pathCount < 2) {
            throw new IllegalArgumentException("Route must contain at least two paths");
        }
        this.pathCount = pathCount;
    }

    void start(double now) {
        pathIndex = -1;
        enter(Stage.GATES_SETTLING, now);
    }

    Stage stage() {
        return stage;
    }

    int pathIndex() {
        return pathIndex;
    }

    boolean followingPath() {
        return stage == Stage.DRIVING_TO_PATH_1 || stage == Stage.FOLLOWING_REMAINING_PATHS;
    }

    /** Advance at most one stage, so a slow loop cannot skip an intake's run time. */
    boolean update(double now, boolean reachedPath) {
        switch (stage) {
            case GATES_SETTLING:
                if (now - stageStartedAt >= GATE_SETTLE_SECONDS) {
                    pathIndex = 0;
                    return enter(Stage.DRIVING_TO_PATH_1, now);
                }
                break;
            case DRIVING_TO_PATH_1:
                if (reachedPath) {
                    return enter(Stage.FEEDING_PRELOAD, now);
                }
                break;
            case FEEDING_PRELOAD:
                if (now - stageStartedAt >= PRELOAD_FEED_SECONDS) {
                    return enter(Stage.RUNNING_REAR_INTAKE, now);
                }
                break;
            case RUNNING_REAR_INTAKE:
                if (now - stageStartedAt >= REAR_INTAKE_SECONDS) {
                    return enter(Stage.RUNNING_FRONT_INTAKE, now);
                }
                break;
            case RUNNING_FRONT_INTAKE:
                if (now - stageStartedAt >= FRONT_INTAKE_SECONDS) {
                    pathIndex = 1;
                    return enter(Stage.FOLLOWING_REMAINING_PATHS, now);
                }
                break;
            case FOLLOWING_REMAINING_PATHS:
                if (reachedPath) {
                    if (pathIndex + 1 < pathCount) {
                        pathIndex++;
                        return true;
                    }
                    return enter(Stage.FINISHED, now);
                }
                break;
            default:
                break;
        }
        return false;
    }

    /** Build each command from the same button behavior used by the driver. */
    OperatorControls.Output output() {
        OperatorControls controls = new OperatorControls();
        controls.reset(new OperatorControls.Input());
        OperatorControls.Input input = new OperatorControls.Input();
        if (stage != Stage.READY && stage != Stage.FOLLOWING_REMAINING_PATHS
                && stage != Stage.FINISHED) {
            input.toggleLauncher = true;
            input.universalTransferForward = stage == Stage.FEEDING_PRELOAD
                    || stage == Stage.RUNNING_REAR_INTAKE
                    || stage == Stage.RUNNING_FRONT_INTAKE;
            input.backBumper = stage == Stage.RUNNING_REAR_INTAKE;
            input.frontBumper = stage == Stage.RUNNING_FRONT_INTAKE;
        }
        return controls.update(input);
    }

    private boolean enter(Stage next, double now) {
        stage = next;
        stageStartedAt = now;
        return true;
    }
}
