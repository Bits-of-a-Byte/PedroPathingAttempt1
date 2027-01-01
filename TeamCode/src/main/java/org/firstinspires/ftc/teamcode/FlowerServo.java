package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Holds home at startup and sweeps continuously while gamepad 2 A is held. */
final class FlowerServo {
    // Absolute SDK positions (0.0 to 1.0), not angles or offsets from home.
    static final double HOLD_POSITION = 0.30;
    static final double SWEEP_START_POSITION = 0.35;
    static final double SWEEP_END_POSITION = 0.775;
    // Fast smooth sweep: seconds for 0.40 -> 0.75; the return takes the same time.
    // Increase this if the actual servo cannot reach each endpoint cleanly.
    static final double SWEEP_SECONDS = 0.3;

    private final Servo servo;
    private final FlowerControls controls = new FlowerControls(
            HOLD_POSITION, SWEEP_START_POSITION, SWEEP_END_POSITION, SWEEP_SECONDS);
    private double commandedPosition = Double.NaN;

    FlowerServo(HardwareMap map) {
        this(map.get(Servo.class, "flower"));
    }

    FlowerServo(Servo servo) {
        this.servo = servo;
        servo.setDirection(Servo.Direction.FORWARD);
        servo.scaleRange(0, 1);
        applyPosition(HOLD_POSITION);
    }

    void start() {
        controls.reset();
        applyPosition(HOLD_POSITION);
    }

    void update(boolean buttonHeld, boolean stopAll, double nowSeconds) {
        applyPosition(controls.update(buttonHeld, stopAll, nowSeconds));
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flower commanded position", "%.3f", commandedPosition);
        telemetry.addData("Flower home / sweep", "%.2f / %.2f-%.2f",
                HOLD_POSITION, SWEEP_START_POSITION, SWEEP_END_POSITION);
        telemetry.addData("Flower seconds each way", "%.2f", SWEEP_SECONDS);
        telemetry.addLine("GP2 hold A: flower sweep | release A or press B: return to 0.30");
    }

    private void applyPosition(double position) {
        if (Double.compare(position, commandedPosition) != 0) {
            servo.setPosition(position);
            commandedPosition = position;
        }
    }
}
