package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.util.ElapsedTime;

import static org.firstinspires.ftc.teamcode.Team20841Settings.*;

@TeleOp(name = "20841 TeleOp", group = "20841")
public class Team20841TeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        DcMotor backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);
        DcMotor intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        DcMotor transfer = hardwareMap.get(DcMotor.class, TRANSFER_NAME);
        DcMotorEx launcher = hardwareMap.get(DcMotorEx.class, LAUNCHER_NAME);
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, SERVO_NAME);

        // Edit all directions in Team20841Settings.
        frontLeft.setDirection(FRONT_LEFT_DIRECTION);
        frontRight.setDirection(FRONT_RIGHT_DIRECTION);
        backLeft.setDirection(BACK_LEFT_DIRECTION);
        backRight.setDirection(BACK_RIGHT_DIRECTION);
        intake.setDirection(INTAKE_DIRECTION);
        transfer.setDirection(TRANSFER_DIRECTION);
        launcher.setDirection(LAUNCHER_DIRECTION);
        servo.setDirection(SERVO_DIRECTION);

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
        // Correct only this launcher's in-memory motor profile.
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

        telemetry.addLine("20841 ready. Servo moves to its default position on START.");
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
                double forward = FORWARD_INPUT_DIRECTION * gamepad1.left_stick_y;
                double strafe = STRAFE_INPUT_DIRECTION * gamepad1.left_stick_x;
                double turn = TURN_INPUT_DIRECTION * gamepad1.right_stick_x;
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
