package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Hardware used by gamepad 2; all directions and gate presets are configured here. */
final class OperatorHardware {
    // goBILDA 6000 RPM, 1:1 launcher motor (motor-shaft RPM).
    private static final double LAUNCHER_TICKS_PER_REV = 28.0;
    private static final double LAUNCHER_MAX_RPM = 6000.0;

    // Starting hub velocity PIDF gains; tune these on the actual launcher.
    private static final double LAUNCHER_P = 23.0;
    private static final double LAUNCHER_I = 0.3;
    private static final double LAUNCHER_D = 0.0;
    private static final double LAUNCHER_F_MULTIPLIER = 1.0;
    private static final double LAUNCHER_READY_TOLERANCE_RPM = 100.0;

    // Counter roller: another 1:1, 6000 RPM goBILDA motor with its own encoder.
    // private static final String COUNTER_ROLLER_NAME = "counterRoller";
    // private static final DcMotorSimple.Direction COUNTER_ROLLER_DIRECTION = DcMotorSimple.Direction.FORWARD;
    // private static final double COUNTER_ROLLER_TARGET_RPM = 4000.0;
    // private static final double COUNTER_ROLLER_TICKS_PER_REV = 28.0;
    // private static final double COUNTER_ROLLER_MAX_RPM = 6000.0;
    // // Starting PIDF gains; tune independently for the counter roller's load.
    // private static final double COUNTER_ROLLER_P = 23.0;
    // private static final double COUNTER_ROLLER_I = 0.3;
    // private static final double COUNTER_ROLLER_D = 0.0;
    // private static final double COUNTER_ROLLER_F_MULTIPLIER = 1.0;

    // Initial estimates: 0.0 stowed and 0.5 deployed (half of the SDK position range).
    // Actual angles depend on the MINI MK2's programmed limits and horn placement.
    // Adjust each gate separately after checking the mechanism's travel; values must be in [0, 1].
    private static final double FRONT_GATE_STOWED = 0.25;
    private static final double FRONT_GATE_DEPLOYED = 0.75;
    private static final double BACK_GATE_STOWED = 0.25;
    private static final double BACK_GATE_DEPLOYED = 0.75;

    private final DcMotor frontIntake;
    private final DcMotor backIntake;
    private final DcMotorEx launcher;
    // private final DcMotorEx counterRoller;
    private final double launcherTicksPerRev;
    private final double launcherMaxRpm;
    private final String launcherConfigurationError;
    // private final double counterRollerTicksPerRev;
    // private final double counterRollerMaxRpm;
    // private final String counterRollerConfigurationError;
    private final CRServo frontTransfer;
    private final CRServo frontMiddleTransfer;
    private final CRServo backTransfer;
    private final CRServo backMiddleTransfer;
    private final CRServo middleTransfer;
    private final Servo frontGate;
    private final Servo backGate;
    private String gateState = "Not commanded";
    private boolean launcherReadyNotified;
    private OperatorControls.Output lastOutput = new OperatorControls.Output(
            0, 0, 0, 0, 0, 0, OperatorControls.GateCommand.NONE);

    OperatorHardware(HardwareMap map) {
        frontIntake = map.get(DcMotor.class, "iF");
        backIntake = map.get(DcMotor.class, "iB");
        launcher = map.get(DcMotorEx.class, "oM");
        // counterRoller = map.get(DcMotorEx.class, COUNTER_ROLLER_NAME);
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
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        // Opposite motor direction is the starting point; verify with the installed rollers.
        // counterRoller.setDirection(COUNTER_ROLLER_DIRECTION);
        // Reverse maxft for both the RB toggle and RT override.
        frontTransfer.setDirection(DcMotorSimple.Direction.REVERSE);
        frontMiddleTransfer.setDirection(DcMotorSimple.Direction.REVERSE);
        backTransfer.setDirection(DcMotorSimple.Direction.FORWARD);
        backMiddleTransfer.setDirection(DcMotorSimple.Direction.REVERSE);
        middleTransfer.setDirection(DcMotorSimple.Direction.FORWARD);

        frontIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // The SDK's generic goBILDA profile defaults to a 60 RPM gearbox.
        // Clone and correct only oM's profile before configuring velocity control.
        MotorConfigurationType launcherType = launcher.getMotorType().clone();
        launcherType.setTicksPerRev(LAUNCHER_TICKS_PER_REV);
        launcherType.setMaxRPM(LAUNCHER_MAX_RPM);
        launcherType.setGearing(1.0);
        launcherType.setAchieveableMaxRPMFraction(1.0);
        launcher.setMotorType(launcherType);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Targets and measured RPM refer to the actual motor shaft.
        launcherTicksPerRev = launcher.getMotorType().getTicksPerRev();
        launcherMaxRpm = launcher.getMotorType().getMaxRPM();
        double maxTicksPerSecond = launcherMaxRpm * launcherTicksPerRev / 60.0;
        if (!Double.isFinite(launcherTicksPerRev) || launcherTicksPerRev <= 0
                || !Double.isFinite(maxTicksPerSecond) || maxTicksPerSecond <= 0) {
            launcherConfigurationError = "Launcher disabled: invalid goBILDA 6000 RPM motor parameters.";
        } else {
            launcherConfigurationError = null;
            // Estimate feedforward from configured no-load speed, then tune the multiplier.
            double f = LAUNCHER_F_MULTIPLIER * 32767.0 / maxTicksPerSecond;
            launcher.setVelocityPIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, f);
        }
        // Give the counter roller its own corrected motor profile and velocity controller.
        // MotorConfigurationType counterRollerType = counterRoller.getMotorType().clone();
        // counterRollerType.setTicksPerRev(COUNTER_ROLLER_TICKS_PER_REV);
        // counterRollerType.setMaxRPM(COUNTER_ROLLER_MAX_RPM);
        // counterRollerType.setGearing(1.0);
        // counterRollerType.setAchieveableMaxRPMFraction(1.0);
        // counterRoller.setMotorType(counterRollerType);
        // counterRoller.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // counterRollerTicksPerRev = counterRoller.getMotorType().getTicksPerRev();
        // counterRollerMaxRpm = counterRoller.getMotorType().getMaxRPM();
        // double counterMaxTicksPerSecond = counterRollerMaxRpm * counterRollerTicksPerRev / 60.0;
        // if (!Double.isFinite(counterRollerTicksPerRev) || counterRollerTicksPerRev <= 0
                // || !Double.isFinite(counterMaxTicksPerSecond) || counterMaxTicksPerSecond <= 0) {
            // counterRollerConfigurationError =
                    // "Counter roller disabled: invalid goBILDA 6000 RPM motor parameters.";
        // } else {
            // counterRollerConfigurationError = null;
            // double f = COUNTER_ROLLER_F_MULTIPLIER * 32767.0 / counterMaxTicksPerSecond;
            // counterRoller.setVelocityPIDFCoefficients(
                    // COUNTER_ROLLER_P, COUNTER_ROLLER_I, COUNTER_ROLLER_D, f);
        // }
        frontIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // counterRoller.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Gate positions are applied only after an operator command, never during INIT.
    }

    void apply(OperatorControls.Output output) {
        frontIntake.setPower(output.frontIntake);
        backIntake.setPower(output.backIntake);
        // Swap only the servo pairs; LB/LT still use iF and RB/RT still use iB.
        frontTransfer.setPower(output.backTransfers);
        frontMiddleTransfer.setPower(output.frontMiddleTransfer);
        backTransfer.setPower(output.frontTransfers);
        backMiddleTransfer.setPower(output.backMiddleTransfer);
        boolean motorsConfigured = launcherConfigurationError == null;
        //         && counterRollerConfigurationError == null;
        boolean launcherEnabled = motorsConfigured && output.launcherRpm > 0;
        // Use velocity commands for both start and stop; the hub caches setPower separately.
        launcher.setVelocity(launcherEnabled ? output.launcherRpm * launcherTicksPerRev / 60.0 : 0);
        // counterRoller.setVelocity(launcherEnabled
                // ? COUNTER_ROLLER_TARGET_RPM * counterRollerTicksPerRev / 60.0 : 0);
        middleTransfer.setPower(motorsConfigured ? output.middleTransfer : 0);
        lastOutput = output;
        if (!launcherEnabled) {
            launcherReadyNotified = false;
        }

        // Apply immediately; the autonomous OpMode owns its separate settling delay.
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

    /** Returns true once per activation when the launcher reaches its target. */
    boolean consumeLauncherReadyNotification() {
        if (launcherReadyNotified || launcherConfigurationError != null
                // || counterRollerConfigurationError != null
                || lastOutput.launcherRpm <= 0) {
            return false;
        }
        double launcherRpm = launcher.getVelocity() * 60.0 / launcherTicksPerRev;
        // double counterRpm = counterRoller.getVelocity() * 60.0 / counterRollerTicksPerRev;
        if (withinReadyTolerance(launcherRpm, lastOutput.launcherRpm)
                // && withinReadyTolerance(counterRpm, COUNTER_ROLLER_TARGET_RPM)
        ) {
            launcherReadyNotified = true;
            return true;
        }
        return false;
    }

    private static boolean withinReadyTolerance(double measuredRpm, double targetRpm) {
        double tolerance = Math.min(LAUNCHER_READY_TOLERANCE_RPM, targetRpm * 0.05);
        return Double.isFinite(measuredRpm) && Math.abs(targetRpm - measuredRpm) <= tolerance;
    }

    void stop() {
        launcherReadyNotified = false;
        frontIntake.setPower(0);
        backIntake.setPower(0);
        launcher.setVelocity(0);
        // counterRoller.setVelocity(0);
        frontTransfer.setPower(0);
        frontMiddleTransfer.setPower(0);
        backTransfer.setPower(0);
        backMiddleTransfer.setPower(0);
        middleTransfer.setPower(0);
        lastOutput = new OperatorControls.Output(0, 0, 0, 0, 0, 0, OperatorControls.GateCommand.NONE);
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("GP2 LB/LT intake / transfers", "%.2f / %.2f",
                lastOutput.frontIntake, lastOutput.frontTransfers);
        telemetry.addData("GP2 RB/RT intake / transfers", "%.2f / %.2f",
                lastOutput.backIntake, lastOutput.backTransfers);
        // These report commands and configured ports, not physical servo motion.
        telemetry.addData("Rear maxbt / maxmbt command", "%.2f / %.2f",
                backTransfer.getPower(), backMiddleTransfer.getPower());
        telemetry.addData("maxbt hub/port", backTransfer.getConnectionInfo());
        telemetry.addData("maxmbt hub/port", backMiddleTransfer.getConnectionInfo());
        boolean motorsConfigured = launcherConfigurationError == null;
        //         && counterRollerConfigurationError == null;
        double targetRpm = lastOutput.launcherRpm;
        telemetry.addData("Launcher state", !motorsConfigured ? "DISABLED"
                : targetRpm > 0 ? "PIDF ON" : "OFF");
        telemetry.addData("Launcher target (RPM)", "%.0f", targetRpm);
        telemetry.addData("Launcher motor type", "goBILDA 6000 RPM (1:1 runtime profile)");
        telemetry.addData("Launcher oM hub/port", launcher.getConnectionInfo());
        telemetry.addData("Launcher target (ticks/s)", "%.1f",
                targetRpm * launcherTicksPerRev / 60.0);
        telemetry.addData("Launcher config (ticks/rev | max RPM)", "%.2f | %.0f",
                launcherTicksPerRev, launcherMaxRpm);
        double encoderTicksPerSecond = launcher.getVelocity();
        telemetry.addData("Launcher encoder (ticks/s | count)", "%.0f | %d",
                encoderTicksPerSecond, launcher.getCurrentPosition());
        telemetry.addData("Launcher mode", launcher.getMode());
        if (Double.isFinite(launcherTicksPerRev) && launcherTicksPerRev > 0) {
            double measuredRpm = encoderTicksPerSecond * 60.0 / launcherTicksPerRev;
            telemetry.addData("Launcher measured (RPM)", "%.0f", measuredRpm);
            telemetry.addData("Launcher error (RPM)", "%.0f", targetRpm - measuredRpm);
        }
        if (launcherConfigurationError != null) {
            telemetry.addLine(launcherConfigurationError);
        } else if (launcherMaxRpm < OperatorControls.LAUNCHER_TARGET_RPM) {
            // Motor metadata may be incorrect; warn without forcing the Y command to zero.
            telemetry.addLine("Launcher target exceeds the 6000 RPM motor rating.");
        }
        // double counterTargetRpm = motorsConfigured && targetRpm > 0 ? COUNTER_ROLLER_TARGET_RPM : 0;
        // double counterMeasuredRpm = counterRoller.getVelocity() * 60.0 / counterRollerTicksPerRev;
        // telemetry.addData("Counter roller state", !motorsConfigured ? "DISABLED"
                // : counterTargetRpm > 0 ? "PIDF ON" : "OFF");
        // telemetry.addData("Counter roller target / measured (RPM)", "%.0f / %.0f",
                // counterTargetRpm, counterMeasuredRpm);
        // telemetry.addData("Counter roller error (RPM)", "%.0f", counterTargetRpm - counterMeasuredRpm);
        // telemetry.addData("Counter roller hub/port", counterRoller.getConnectionInfo());
        // telemetry.addData("Counter roller config (ticks/rev | max RPM)", "%.2f | %.0f",
                // counterRollerTicksPerRev, counterRollerMaxRpm);
        // if (counterRollerConfigurationError != null) {
            // telemetry.addLine(counterRollerConfigurationError);
        // }
        telemetry.addData("Middle commands (maxmt / maxmft / maxmbt)", "%.2f / %.2f / %.2f",
                motorsConfigured ? lastOutput.middleTransfer : 0,
                lastOutput.frontMiddleTransfer, lastOutput.backMiddleTransfer);
        telemetry.addData("Intake gates", gateState);
        if (!gatesConfigured()) {
            telemetry.addLine("minigf/minigb: set calibrated stowed/deployed positions in OperatorHardware.");
        }
        telemetry.addLine("GP2 LB/RB: toggle front/rear intake | LT/RT: hold reverse override");
        telemetry.addLine("LB/LT: iF + maxbt + maxmbt (reversed)");
        telemetry.addLine("RB/RT: iB + maxft (reversed) + maxmft (reversed)");
        // telemetry.addData("GP2 Y launcher toggle", "%.0f / %.0f RPM | hold X: feed | B: stop mechanisms",
        //         OperatorControls.LAUNCHER_TARGET_RPM, COUNTER_ROLLER_TARGET_RPM);
        telemetry.addData("GP2 Y launcher toggle", "%.0f RPM | hold X: feed | B: stop mechanisms",
                OperatorControls.LAUNCHER_TARGET_RPM);
        // telemetry.addLine("GP2 rumbles when both rollers are within 5% of target, capped at +/- 100 RPM.");
        telemetry.addLine("GP2 rumbles when the launcher is within 5% of target, capped at +/- 100 RPM.");
        telemetry.addLine("GP2 R3/L3: middle transfers (launcher ON); reverse intake takes priority on its pair");
        telemetry.addLine("Both stick buttons stop unclaimed middle transfers");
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
