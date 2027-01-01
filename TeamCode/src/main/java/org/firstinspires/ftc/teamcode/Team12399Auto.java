package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "12399 Forward Auto", group = "12399")
public class Team12399Auto extends LinearOpMode {
    // Change these if team 12399 needs a different distance or speed.
    private static final double DRIVE_POWER = 0.4;
    private static final long DRIVE_TIME_MS = 750;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "fL");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "fR");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "bL");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "bR");

        // Keep these directions consistent with Team12399TeleOp.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        DcMotor[] driveMotors = {frontLeft, frontRight, backLeft, backRight};
        for (DcMotor motor : driveMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine("12399 forward auto ready.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            return;
        }

        try {
            for (DcMotor motor : driveMotors) {
                // Negative power moves this robot forward.
                motor.setPower(-DRIVE_POWER);
            }
            sleep(DRIVE_TIME_MS);
        } finally {
            for (DcMotor motor : driveMotors) {
                motor.setPower(0);
            }
        }
    }
}
