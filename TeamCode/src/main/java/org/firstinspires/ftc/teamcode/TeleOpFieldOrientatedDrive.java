package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Standalone driver-assist TeleOp. The robot's position and facing direction at START
 * define this run's origin and field-forward. Back changes only the driving reference.
 */
@TeleOp(name = "Field Centric Drive", group = "TeamCode")
public class TeleOpFieldOrientatedDrive extends OpMode {
    private Follower follower;
    private TeleOpDriveControls controls;
    private TeleOpDriveControls.Command command;
    private String sensorFault;
    private final OperatorControls operatorControls = new OperatorControls();
    private OperatorHardware operatorHardware;

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(100);
        operatorHardware = new OperatorHardware(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.stop();
        follower.drivetrain.stop();
        follower.setPose(Pose.zero());

        Vector2D headingBrake = Constants.foresightConfig.headingBrakeCoefficients.get();
        controls = new TeleOpDriveControls(Constants.foresightConfig.headingFeedback.get(),
                headingBrake.x(), headingBrake.y());
        controls.reset(0);
        showTelemetry(true);
    }

    @Override
    public void init_loop() {
        // Refresh telemetry without running a motor-control update before START.
        follower.localizer.update();
        showTelemetry(true);
    }

    @Override
    public void start() {
        resetRuntime();
        operatorControls.reset(readOperatorInput());
        operatorHardware.stop();
        follower.setPose(Pose.zero());
        controls.reset(0);
        follower.manual(DrivePowers.zero());
    }

    @Override
    public void loop() {
        operatorHardware.apply(operatorControls.update(readOperatorInput()));
        Pose pose = follower.pose();
        double linearSpeed = follower.velocity().toVector2D().magnitude();
        double angularSpeed = follower.velocity().omega;
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading()) || !Double.isFinite(linearSpeed)
                || !Double.isFinite(angularSpeed)) {
            sensorFault = "Invalid Pinpoint reading: drivetrain stopped";
            controls.disableAssists();
            follower.stop();
            follower.drivetrain.stop();
            follower.localizer.update();
            showTelemetry(false);
            return;
        }
        sensorFault = null;

        TeleOpDriveControls.Input input = new TeleOpDriveControls.Input();
        // Pedro uses positive left strafe and counterclockwise turn.
        input.forward = -gamepad1.left_stick_y;
        input.left = -gamepad1.left_stick_x;
        input.turn = -gamepad1.right_stick_x;
        input.slowTrigger = gamepad1.right_trigger;
        input.toggleHold = gamepad1.a;
        input.cancel = gamepad1.b;
        input.resetForward = gamepad1.back;
        input.up = gamepad1.dpad_up;
        input.leftHeading = gamepad1.dpad_left;
        input.down = gamepad1.dpad_down;
        input.rightHeading = gamepad1.dpad_right;

        command = controls.update(input, pose.heading(), linearSpeed, angularSpeed,
                getRuntime(), follower.holding());
        if (command.mode == TeleOpDriveControls.Mode.HOLD) {
            if (!follower.holding()) {
                // Capture once; recapturing each loop would let the target drift.
                follower.hold(pose, true);
            }
        } else {
            // Manual commands also cancel a previous position hold immediately.
            follower.manual(command.powers);
        }

        follower.update();
        showTelemetry(false);
    }

    @Override
    public void stop() {
        try {
            if (operatorHardware != null) {
                operatorHardware.stop();
            }
        } finally {
            if (follower != null) {
                follower.stop();
                // Follower.stop changes mode; stop motors immediately without another update.
                follower.drivetrain.stop();
            }
        }
    }

    private OperatorControls.Input readOperatorInput() {
        OperatorControls.Input input = new OperatorControls.Input();
        input.frontBumper = gamepad2.left_bumper;
        input.backBumper = gamepad2.right_bumper;
        input.frontTrigger = gamepad2.left_trigger;
        input.backTrigger = gamepad2.right_trigger;
        input.toggleLauncher = gamepad2.y;
        input.feed = gamepad2.x;
        input.stopAll = gamepad2.b;
        input.deployGates = gamepad2.dpad_down;
        input.stowGates = gamepad2.dpad_up;
        return input;
    }

    private void showTelemetry(boolean initializing) {
        Pose pose = follower.pose();
        telemetry.addData("X / Y (in)", "%.2f / %.2f", pose.x(), pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Drive mode", sensorFault != null ? "SENSOR FAULT"
                : initializing || command == null ? "READY" : command.mode);
        telemetry.addData("Follower mode", follower.mode());
        telemetry.addData("Speed scale", "%.0f%%", 100 * (command == null ? 1 : command.speedScale));
        telemetry.addData("Position hold", controls.holdEnabled() ? "ENABLED" : "OFF");
        telemetry.addData("Field-forward (deg)", "%.1f", Math.toDegrees(controls.fieldForwardHeading()));
        if (command != null && command.mode == TeleOpDriveControls.Mode.SNAP) {
            telemetry.addData("Snap target (deg)", "%.1f", Math.toDegrees(controls.targetHeading()));
        }
        if (controls.snapTimedOut()) {
            telemetry.addLine("Last snap timed out; manual control restored.");
        }
        if (sensorFault != null) {
            telemetry.addLine(sensorFault);
        }
        if (initializing) {
            telemetry.addLine("Keep still during calibration; point field-forward before START.");
        }
        telemetry.addLine("Left stick: move | Right stick: turn | Right trigger: slow");
        telemetry.addLine("A: toggle hold | B: cancel assists | Back/Share: reset field-forward");
        telemetry.addLine("D-pad: snap heading | Right stick overrides snap");
        if (operatorHardware != null) {
            operatorHardware.addTelemetry(telemetry);
        }
        telemetry.update();
    }
}
