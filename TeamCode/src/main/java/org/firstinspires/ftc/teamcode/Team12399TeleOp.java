package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "12399 TeleOp", group = "12399")
public class Team12399TeleOp extends LinearOpMode {
    // Adjust these values for team 12399's robot.
    private static final double DRIVE_POWER = 1.0;
    private static final double INTAKE_POWER = 0.8;
    private static final double TRANSFER_POWER = 1.0;
    static final double LAUNCHER_TARGET_RPM = 2350.0;

    // Test positions for the Axon MINI MK2. Values must be between 0.0 and 1.0.
    private static final double SERVO_DEFAULT_POSITION = 0.70            ;
    private static final double SERVO_HELD_POSITION = 0.45;

    // goBILDA 6000 RPM Yellow Jacket, with its encoder on the 1:1 motor shaft.
    private static final double LAUNCHER_TICKS_PER_REV = 28.0;
    private static final double LAUNCHER_MAX_RPM = 6000.0;

    // Initial velocity PIDF values. Tune these on the actual launcher.
    private static final double LAUNCHER_F = 32767.0
            / (LAUNCHER_MAX_RPM * LAUNCHER_TICKS_PER_REV / 60.0);
    private static final double LAUNCHER_P = 0.1 * LAUNCHER_F;
    private static final double LAUNCHER_I = 0.01 * LAUNCHER_F;
    private static final double LAUNCHER_D = 0.0;

    private static final double READY_TOLERANCE_RPM = 100.0;
    private static final double READY_RELEASE_TOLERANCE_RPM = 175.0;
    private static final double READY_SETTLE_SECONDS = 0.20;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "fL");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "fR");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "bL");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "bR");
        DcMotor intake = hardwareMap.get(DcMotor.class, "iM");
        DcMotor transfer = hardwareMap.get(DcMotor.class, "tM");
        DcMotorEx launcher = hardwareMap.get(DcMotorEx.class, "oM");
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, "servo");

        // Change individual motor directions if they run the wrong way on this robot.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotor[] driveMotors = {frontLeft, frontRight, backLeft, backRight};
        for (DcMotor motor : driveMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        intake.setPower(0);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setPower(0);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        setLauncherEnabled(launcher, false);
        // Correct only this motor's in-memory profile; do not depend on the selected gearbox.
        MotorConfigurationType launcherType = launcher.getMotorType().clone();
        launcherType.setTicksPerRev(LAUNCHER_TICKS_PER_REV);
        launcherType.setMaxRPM(LAUNCHER_MAX_RPM);
        launcherType.setGearing(1.0);
        launcherType.setAchieveableMaxRPMFraction(1.0);
        launcher.setMotorType(launcherType);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setVelocityPIDFCoefficients(
                LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F);

        // The MINI MK2's full PWM range is 500–2500 microseconds.
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500));

        telemetry.addLine("12399 ready. Servo moves to its default position on START.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            return;
        }

        Toggle intakeToggle = new Toggle(gamepad2.a);
        Toggle transferToggle = new Toggle(gamepad2.b);
        Toggle launcherToggle = new Toggle(gamepad2.y);
        LauncherReadyDetector readyDetector = new LauncherReadyDetector();
        ElapsedTime timer = new ElapsedTime();

        try {
            servo.setPosition(SERVO_DEFAULT_POSITION);
            while (opModeIsActive()) {
                // Gamepad 1: left stick drives and strafes; right stick turns.
                double forward = gamepad1.left_stick_y;
                double strafe = gamepad1.left_stick_x;
                double turn = -gamepad1.right_stick_x;
                double scale = Math.max(1.0,
                        Math.abs(forward) + Math.abs(strafe) + Math.abs(turn));
                frontLeft.setPower(DRIVE_POWER * (forward + strafe + turn) / scale);
                frontRight.setPower(DRIVE_POWER * (forward - strafe - turn) / scale);
                backLeft.setPower(DRIVE_POWER * (forward - strafe + turn) / scale);
                backRight.setPower(DRIVE_POWER * (forward + strafe - turn) / scale);

                // Gamepad 2: A intake, B transfer, Y launcher, X servo.
                intakeToggle.update(gamepad2.a);
                transferToggle.update(gamepad2.b);
                launcherToggle.update(gamepad2.y);
                // Bumpers reverse while held, then restore the previous toggle state.
                intake.setPower(intakeToggle.power(gamepad2.left_bumper, INTAKE_POWER));
                transfer.setPower(transferToggle.power(gamepad2.right_bumper, TRANSFER_POWER));
                setLauncherEnabled(launcher, launcherToggle.enabled);
                servo.setPosition(gamepad2.x ? SERVO_HELD_POSITION : SERVO_DEFAULT_POSITION);

                double launcherRpm = launcher.getVelocity() * 60.0 / LAUNCHER_TICKS_PER_REV;
                if (readyDetector.update(launcherToggle.enabled, launcherRpm, timer.seconds())) {
                    gamepad2.rumble(250);
                }

                telemetry.addData("Launcher", launcherToggle.enabled
                        ? (readyDetector.ready ? "READY" : "Spinning up") : "OFF");
                telemetry.addData("Launcher RPM", "%.0f / %.0f", launcherRpm,
                        launcherToggle.enabled ? LAUNCHER_TARGET_RPM : 0.0);
                telemetry.addData("Intake", gamepad2.left_bumper ? "REVERSE"
                        : intakeToggle.enabled ? "ON" : "OFF");
                telemetry.addData("Transfer", gamepad2.right_bumper ? "REVERSE"
                        : transferToggle.enabled ? "ON" : "OFF");
                telemetry.addData("Servo position", "%.2f",
                        gamepad2.x ? SERVO_HELD_POSITION : SERVO_DEFAULT_POSITION);
                telemetry.update();
                idle();
            }
        } finally {
            for (DcMotor motor : driveMotors) {
                motor.setPower(0);
            }
            intake.setPower(0);
            transfer.setPower(0);
            setLauncherEnabled(launcher, false);
        }
    }

    // Always use velocity, including zero: mixing setPower and setVelocity can skip a stop.
    static void setLauncherEnabled(DcMotorEx launcher, boolean enabled) {
        launcher.setVelocity(enabled ? LAUNCHER_TARGET_RPM * LAUNCHER_TICKS_PER_REV / 60.0 : 0.0);
    }

    // Each button toggles only on a new press, not continuously while held.
    static final class Toggle {
        boolean enabled;
        private boolean wasPressed;

        Toggle(boolean pressedAtStart) {
            wasPressed = pressedAtStart;
        }

        void update(boolean pressed) {
            if (pressed && !wasPressed) {
                enabled = !enabled;
            }
            wasPressed = pressed;
        }

        double power(boolean reverse, double forwardPower) {
            return reverse ? -forwardPower : enabled ? forwardPower : 0.0;
        }
    }

    // Require a stable speed before rumbling; use a wider range to reset readiness.
    static final class LauncherReadyDetector {
        boolean ready;
        private double withinRangeSince = Double.NaN;

        boolean update(boolean enabled, double measuredRpm, double nowSeconds) {
            if (!enabled || !Double.isFinite(measuredRpm)) {
                ready = false;
                withinRangeSince = Double.NaN;
                return false;
            }

            double error = Math.abs(LAUNCHER_TARGET_RPM - measuredRpm);
            if (ready) {
                if (error > READY_RELEASE_TOLERANCE_RPM) {
                    ready = false;
                    withinRangeSince = Double.NaN;
                }
                return false;
            }
            if (error > READY_TOLERANCE_RPM) {
                withinRangeSince = Double.NaN;
                return false;
            }
            if (Double.isNaN(withinRangeSince)) {
                withinRangeSince = nowSeconds;
                return false;
            }
            if (nowSeconds - withinRangeSince >= READY_SETTLE_SECONDS) {
                ready = true;
                return true;
            }
            return false;
        }
    }
}
