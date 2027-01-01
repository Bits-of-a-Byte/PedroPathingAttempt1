package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import static org.firstinspires.ftc.teamcode.Team20841Settings.*;

@Autonomous(name = "20841 Forward Auto", group = "20841")
public class Team20841Auto extends LinearOpMode {
    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        DcMotor backRight = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);

        // Shared with the TeleOp so each motor uses the same direction in both.
        frontLeft.setDirection(FRONT_LEFT_DIRECTION);
        frontRight.setDirection(FRONT_RIGHT_DIRECTION);
        backLeft.setDirection(BACK_LEFT_DIRECTION);
        backRight.setDirection(BACK_RIGHT_DIRECTION);

        DcMotor[] driveMotors = {frontLeft, frontRight, backLeft, backRight};
        for (DcMotor motor : driveMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        telemetry.addLine("20841 forward auto ready.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            return;
        }

        try {
            for (DcMotor motor : driveMotors) {
                motor.setPower(AUTO_DRIVE_POWER);
            }
            sleep(AUTO_DRIVE_TIME_MS);
        } finally {
            for (DcMotor motor : driveMotors) {
                motor.setPower(0);
            }
        }
    }
}
