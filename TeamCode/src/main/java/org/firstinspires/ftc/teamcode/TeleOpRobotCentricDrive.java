package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.GuardedLocalizer;

/**
 * Robot-centric driver-assist TeleOp. The robot's facing direction at START defines
 * the snap-heading reference; Back resets that reference.
 */
@TeleOp(name = "Robot Centric Drive", group = "TeamCode")
public class TeleOpRobotCentricDrive extends OpMode {
    private static final double TELEMETRY_INTERVAL_SECONDS = 0.10;
    private double nextTelemetryTime;
    private Follower follower;
    private TeleOpDriveControls controls;
    private TeleOpDriveControls.Command command;
    private String sensorFault;
    private final OperatorControls operatorControls = new OperatorControls();
    private OperatorHardware operatorHardware;
    private FlowerServo flower;

    @Override
    public void init() {
        nextTelemetryTime = 0;
        telemetry.setMsTransmissionInterval(100);
        operatorHardware = new OperatorHardware(hardwareMap);
        flower = new FlowerServo(hardwareMap);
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
        try {
            follower.localizer.update();
            sensorFault = null;
        } catch (GuardedLocalizer.Fault fault) {
            sensorFault = fault.getMessage() + ": drivetrain stopped";
        }
        showTelemetry(true);
    }

    @Override
    public void start() {
        resetRuntime();
        nextTelemetryTime = 0;
        operatorControls.reset(readOperatorInput());
        operatorHardware.stop();
        flower.start();
        gamepad2.stopRumble();
        follower.setPose(Pose.zero());
        controls.reset(0, readDriveInput());
        command = null;
        follower.manual(DrivePowers.zero());
    }

    @Override
    public void loop() {
        // Send the flower target before other mechanism and drive work each loop.
        flower.update(gamepad2.a, gamepad2.b, getRuntime());
        operatorHardware.apply(operatorControls.update(readOperatorInput()));
        if (operatorHardware.consumeLauncherReadyNotification()) {
            gamepad2.rumble(1.0, 1.0, 250);
        }
        try {
            if (sensorFault != null) {
                // Retry with the drive stopped; held assist buttons must be rearmed after recovery.
                follower.localizer.update();
                controls.reset(controls.fieldForwardHeading(), readDriveInput());
            }
            updateDrive();
            sensorFault = null;
        } catch (GuardedLocalizer.Fault fault) {
            sensorFault = fault.getMessage() + ": drivetrain stopped";
            command = null;
            controls.reset(controls.fieldForwardHeading(), readDriveInput());
            follower.stop();
            follower.drivetrain.stop();
        }
        showTelemetry(false);
    }

    private void updateDrive() {
        Pose pose = follower.pose();
        double linearSpeed = follower.velocity().toVector2D().magnitude();
        double angularSpeed = follower.velocity().omega;
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading()) || !Double.isFinite(linearSpeed)
                || !Double.isFinite(angularSpeed)) {
            throw new GuardedLocalizer.Fault("Invalid Pinpoint reading", null);
        }
        command = controls.update(readDriveInput(), pose.heading(), linearSpeed, angularSpeed,
                getRuntime(), follower.holding());
        if (command.mode == TeleOpDriveControls.Mode.HOLD) {
            if (!follower.holding()) {
                // Capture once; recapturing each loop would let the target drift.
                follower.hold(pose, true);
            }
        } else {
            // Manual commands also cancel a previous position hold immediately.
            follower.manual(robotCentricPowers(command.powers, pose.heading(),
                    controls.fieldForwardHeading()));
        }
        follower.update();
    }

    // Undo the field-centric translation rotation while keeping the shared controls'
    // snap turn, scaling, and assist decisions unchanged.
    static DrivePowers robotCentricPowers(DrivePowers powers, double heading,
                                         double snapForwardHeading) {
        return ManualDrive.fieldCentric(powers, snapForwardHeading - heading);
    }

    private TeleOpDriveControls.Input readDriveInput() {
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
        return input;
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
            gamepad2.stopRumble();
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
        input.universalTransferForward = gamepad2.right_stick_button;
        input.universalTransferReverse = gamepad2.left_stick_button;
        input.stopAll = gamepad2.b;
        input.deployGates = gamepad2.dpad_down;
        input.stowGates = gamepad2.dpad_up;
        return input;
    }

    private void showTelemetry(boolean initializing) {
        // Transmission throttling alone does not throttle the hardware reads below.
        // Skip those reads and formatting between telemetry frames to keep control updates fast.
        double now = getRuntime();
        if (now < nextTelemetryTime) {
            return;
        }
        nextTelemetryTime = now + TELEMETRY_INTERVAL_SECONDS;
        Pose pose = follower.pose();
        telemetry.addData("X / Y (in)", "%.2f / %.2f", pose.x(), pose.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("Drive mode", sensorFault != null ? "SENSOR FAULT"
                : initializing || command == null ? "READY" : command.mode);
        telemetry.addData("Follower mode", follower.mode());
        telemetry.addData("Speed scale", "%.0f%%", 100 * (command == null ? 1 : command.speedScale));
        telemetry.addData("Position hold", controls.holdEnabled() ? "ENABLED" : "OFF");
        telemetry.addData("Snap forward (deg)", "%.1f", Math.toDegrees(controls.fieldForwardHeading()));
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
            telemetry.addLine("Keep still during calibration; face snap-forward before START.");
        }
        telemetry.addLine("Left stick: robot-centric move | Right stick: turn | Right trigger: slow");
        telemetry.addLine("GP1 A: toggle hold | B: cancel assists | Back/Share: reset snap-forward");
        telemetry.addLine("D-pad: snap heading | Right stick overrides snap");
        if (operatorHardware != null) {
            operatorHardware.addTelemetry(telemetry);
        }
        if (flower != null) {
            flower.addTelemetry(telemetry);
        }
        telemetry.update();
    }
}
