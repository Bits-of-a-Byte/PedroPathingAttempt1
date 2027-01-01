package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/** Settings shared only by team 20841's TeleOp and autonomous OpModes. */
final class Team20841Settings {
    private Team20841Settings() { }

    // Names must match the active Robot Controller hardware configuration exactly.
    static final String FRONT_LEFT_NAME = "fL";
    static final String FRONT_RIGHT_NAME = "fR";
    static final String BACK_LEFT_NAME = "bL";
    static final String BACK_RIGHT_NAME = "bR";
    static final String INTAKE_NAME = "iM";
    static final String TRANSFER_NAME = "tM";
    static final String LAUNCHER_NAME = "oM";
    static final String SERVO_NAME = "servo";

    // Change FORWARD to REVERSE (or vice versa) to reverse an individual motor.
    // The four drive directions are used by both TeleOp and auto.
    static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction BACK_LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction BACK_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction TRANSFER_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction LAUNCHER_DIRECTION = DcMotorSimple.Direction.REVERSE;
    static final Servo.Direction SERVO_DIRECTION = Servo.Direction.FORWARD;

    // Use values from 0.0 to 1.0 for these motor power limits.
    static final double DRIVE_POWER = 1.0;
    static final double INTAKE_POWER = 0.8;
    static final double TRANSFER_POWER = 1.0;

    // Change an input multiplier between 1.0 and -1.0 to reverse that stick movement.
    static final double FORWARD_INPUT_DIRECTION = 1.0;
    static final double STRAFE_INPUT_DIRECTION = -1.0;
    static final double TURN_INPUT_DIRECTION = -1.0;

    // Auto uses this signed power for this many milliseconds, then stops.
    // Flip the sign if the auto moves backward after changing motor directions.
    static final double AUTO_DRIVE_POWER = -0.4;
    static final long AUTO_DRIVE_TIME_MS = 750;

    // Servo positions are between 0.0 and 1.0. X on gamepad 2 holds the second position.
    static final double SERVO_DEFAULT_POSITION = 0.70;
    static final double SERVO_HELD_POSITION = 0.45;

    // Launcher target and specifications for the 1:1, 6000 RPM goBILDA motor.
    static final double LAUNCHER_TARGET_RPM = 2200.0;
    static final double LAUNCHER_TICKS_PER_REV = 28.0;
    static final double LAUNCHER_MAX_RPM = 6000.0;

    // Starting encoder velocity PIDF coefficients. Tune these for team 20841's launcher.
    static final double LAUNCHER_F = 32767.0
            / (LAUNCHER_MAX_RPM * LAUNCHER_TICKS_PER_REV / 60.0);
    static final double LAUNCHER_P = 0.1 * LAUNCHER_F;
    static final double LAUNCHER_I = 0.01 * LAUNCHER_F;
    static final double LAUNCHER_D = 0.0;

    // Rumble once the launcher is within tolerance for the specified time.
    static final double READY_TOLERANCE_RPM = 100.0;
    static final double READY_RELEASE_TOLERANCE_RPM = 175.0;
    static final double READY_SETTLE_SECONDS = 0.20;
}
