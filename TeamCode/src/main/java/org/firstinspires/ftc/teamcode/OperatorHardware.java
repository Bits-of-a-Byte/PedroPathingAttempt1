package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Hardware used by gamepad 2; all directions and gate presets are configured here. */
final class OperatorHardware {
    // Fill these with measured SDK positions in [0, 1]. The MINI MK2 travel is programmable:
    // neither 0 -> 1 nor any other normalized interval guarantees 180 degrees without calibration.
    // NaN leaves the gates uncommanded while the other operator controls remain usable.
    private static final double FRONT_GATE_STOWED = Double.NaN;
    private static final double FRONT_GATE_DEPLOYED = Double.NaN;
    private static final double BACK_GATE_STOWED = Double.NaN;
    private static final double BACK_GATE_DEPLOYED = Double.NaN;

    private final DcMotor frontIntake;
    private final DcMotor backIntake;
    private final DcMotor launcher;
    private final CRServo frontTransfer;
    private final CRServo frontMiddleTransfer;
    private final CRServo backTransfer;
    private final CRServo backMiddleTransfer;
    private final CRServo middleTransfer;
    private final Servo frontGate;
    private final Servo backGate;
    private String gateState = "Not commanded";
    private OperatorControls.Output lastOutput = new OperatorControls.Output(
            0, 0, 0, 0, 0, 0, OperatorControls.GateCommand.NONE);

    OperatorHardware(HardwareMap map) {
        frontIntake = map.get(DcMotor.class, "iF");
        backIntake = map.get(DcMotor.class, "iB");
        launcher = map.get(DcMotor.class, "oM");
        frontTransfer = map.get(CRServo.class, "maxft");
        frontMiddleTransfer = map.get(CRServo.class, "maxmft");
        backTransfer = map.get(CRServo.class, "maxbt");
        backMiddleTransfer = map.get(CRServo.class, "maxmbt");
        middleTransfer = map.get(CRServo.class, "maxmt");
        frontGate = map.get(Servo.class, "minigf");
        backGate = map.get(Servo.class, "minigb");

        stop();
        // Flip an individual direction here if its positive power moves away from the launcher.
        frontIntake.setDirection(DcMotorSimple.Direction.FORWARD);
        backIntake.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher.setDirection(DcMotorSimple.Direction.FORWARD);
        frontTransfer.setDirection(DcMotorSimple.Direction.FORWARD);
        frontMiddleTransfer.setDirection(DcMotorSimple.Direction.FORWARD);
        backTransfer.setDirection(DcMotorSimple.Direction.FORWARD);
        backMiddleTransfer.setDirection(DcMotorSimple.Direction.FORWARD);
        middleTransfer.setDirection(DcMotorSimple.Direction.FORWARD);

        frontIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Gate positions are applied only after an operator command, never during INIT.
    }

    void apply(OperatorControls.Output output) {
        frontIntake.setPower(output.frontIntake);
        backIntake.setPower(output.backIntake);
        frontTransfer.setPower(output.frontTransfers);
        frontMiddleTransfer.setPower(output.frontTransfers);
        backTransfer.setPower(output.backTransfers);
        backMiddleTransfer.setPower(output.backTransfers);
        launcher.setPower(output.launcher);
        middleTransfer.setPower(output.middleTransfer);
        lastOutput = output;

        if (output.gates != OperatorControls.GateCommand.NONE) {
            if (!gatesConfigured()) {
                gateState = "Presets needed; no gate movement commanded";
                return;
            }
            boolean deploy = output.gates == OperatorControls.GateCommand.DEPLOY;
            frontGate.setPosition(deploy ? FRONT_GATE_DEPLOYED : FRONT_GATE_STOWED);
            backGate.setPosition(deploy ? BACK_GATE_DEPLOYED : BACK_GATE_STOWED);
            gateState = deploy ? "Deployed (commanded)" : "Stowed (commanded)";
        }
    }

    void stop() {
        frontIntake.setPower(0);
        backIntake.setPower(0);
        launcher.setPower(0);
        frontTransfer.setPower(0);
        frontMiddleTransfer.setPower(0);
        backTransfer.setPower(0);
        backMiddleTransfer.setPower(0);
        middleTransfer.setPower(0);
        lastOutput = new OperatorControls.Output(0, 0, 0, 0, 0, 0, OperatorControls.GateCommand.NONE);
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Operator front intake / transfers", "%.2f / %.2f",
                lastOutput.frontIntake, lastOutput.frontTransfers);
        telemetry.addData("Operator rear intake / transfers", "%.2f / %.2f",
                lastOutput.backIntake, lastOutput.backTransfers);
        telemetry.addData("Launcher power", "%.0f%%", lastOutput.launcher * 100);
        telemetry.addData("Middle transfer power", "%.2f", lastOutput.middleTransfer);
        telemetry.addData("Intake gates", gateState);
        if (!gatesConfigured()) {
            telemetry.addLine("minigf/minigb: set calibrated stowed/deployed positions in OperatorHardware.");
        }
        telemetry.addLine("GP2 LB/RB: toggle front/rear reverse | LT/RT: hold forward override");
        telemetry.addLine("GP2 Y: launcher toggle | hold X: feed | B: stop mechanisms");
        telemetry.addLine("GP2 D-pad down/up: deploy/stow both gates");
    }

    private static boolean gatesConfigured() {
        return validPosition(FRONT_GATE_STOWED) && validPosition(FRONT_GATE_DEPLOYED)
                && validPosition(BACK_GATE_STOWED) && validPosition(BACK_GATE_DEPLOYED)
                && FRONT_GATE_STOWED != FRONT_GATE_DEPLOYED
                && BACK_GATE_STOWED != BACK_GATE_DEPLOYED;
    }

    private static boolean validPosition(double position) {
        return Double.isFinite(position) && position >= 0 && position <= 1;
    }
}
