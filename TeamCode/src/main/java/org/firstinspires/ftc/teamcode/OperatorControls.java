package org.firstinspires.ftc.teamcode;

/** Gamepad 2 mechanism decisions, separate from hardware so overrides can be tested. */
final class OperatorControls {
    static final double INTAKE_POWER = .8;
    static final double INTAKE_POWER1 = .8;
    static final double TRANSFER_POWER = 1.0;
    static final double LAUNCHER_TARGET_RPM = 2800;
    private static final double TRIGGER_DEADBAND = 0.05;

    enum GateCommand { NONE, DEPLOY, STOW }

    static final class Input {
        boolean frontBumper, backBumper;
        double frontTrigger, backTrigger;
        boolean toggleLauncher, feed, stopAll;
        boolean universalTransferForward, universalTransferReverse;
        boolean deployGates, stowGates;
    }

    static final class Output {
        final double frontIntake, backIntake;
        final double frontTransfers, backTransfers;
        // Physical middle servos: maxmft and maxmbt, separate from the outer transfers.
        final double frontMiddleTransfer, backMiddleTransfer;
        final double launcherRpm, middleTransfer;
        final GateCommand gates;

        Output(double frontIntake, double backIntake, double frontTransfers,
               double backTransfers, double launcherRpm, double middleTransfer, GateCommand gates) {
            // Preserve the existing swapped pairs for autonomous and individual commands.
            this(frontIntake, backIntake, frontTransfers, backTransfers,
                    backTransfers, frontTransfers, launcherRpm, middleTransfer, gates);
        }

        Output(double frontIntake, double backIntake, double frontTransfers,
               double backTransfers, double frontMiddleTransfer, double backMiddleTransfer,
               double launcherRpm, double middleTransfer, GateCommand gates) {
            this.frontIntake = frontIntake;
            this.backIntake = backIntake;
            this.frontTransfers = frontTransfers;
            this.backTransfers = backTransfers;
            this.frontMiddleTransfer = frontMiddleTransfer;
            this.backMiddleTransfer = backMiddleTransfer;
            this.launcherRpm = launcherRpm;
            this.middleTransfer = middleTransfer;
            this.gates = gates;
        }
    }

    private boolean frontIntakeEnabled;
    private boolean backIntakeEnabled;
    private boolean launcherEnabled;
    private boolean previousFrontBumper;
    private boolean previousBackBumper;
    private boolean previousLauncherButton;
    private boolean previousDeployButton;
    private boolean previousStowButton;

    void reset(Input input) {
        frontIntakeEnabled = false;
        backIntakeEnabled = false;
        launcherEnabled = false;
        // A button held before START must be released and pressed to toggle a mechanism.
        previousFrontBumper = input.frontBumper;
        previousBackBumper = input.backBumper;
        previousLauncherButton = input.toggleLauncher;
        previousDeployButton = input.deployGates;
        previousStowButton = input.stowGates;
    }

    Output update(Input input) {
        boolean toggleFront = input.frontBumper && !previousFrontBumper;
        boolean toggleBack = input.backBumper && !previousBackBumper;
        boolean toggleLauncher = input.toggleLauncher && !previousLauncherButton;
        boolean deploy = input.deployGates && !previousDeployButton;
        boolean stow = input.stowGates && !previousStowButton;
        previousFrontBumper = input.frontBumper;
        previousBackBumper = input.backBumper;
        previousLauncherButton = input.toggleLauncher;
        previousDeployButton = input.deployGates;
        previousStowButton = input.stowGates;

        if (input.stopAll) {
            frontIntakeEnabled = false;
            backIntakeEnabled = false;
            launcherEnabled = false;
            return new Output(0, 0, 0, 0, 0, 0, GateCommand.NONE);
        }
        if (toggleFront) {
            frontIntakeEnabled = !frontIntakeEnabled;
        }
        if (toggleBack) {
            backIntakeEnabled = !backIntakeEnabled;
        }
        if (toggleLauncher) {
            launcherEnabled = !launcherEnabled;
        }

        double front = intakeCommand(frontIntakeEnabled, input.frontTrigger);
        double back = intakeCommand(backIntakeEnabled, input.backTrigger);
        double frontTransfers = intakeTransferPower(front);
        double backTransfers = intakeTransferPower(back);
        double frontMiddle = backTransfers; // maxmft normally follows RB/RT.
        double backMiddle = frontTransfers; // maxmbt normally follows LB/LT.
        double middle = launcherEnabled && input.feed ? TRANSFER_POWER : 0;

        if (input.universalTransferForward && input.universalTransferReverse) {
            // Conflicting stick buttons stop these servos unless a trigger takes priority.
            frontMiddle = 0;
            backMiddle = 0;
            middle = 0;
        } else if (launcherEnabled
                && (input.universalTransferForward || input.universalTransferReverse)) {
            double direction = input.universalTransferForward ? 1 : -1;
            // Reuse the normal LB/RB latch power; X's feed power has the opposite sign.
            double bumperTransfer = intakeTransferPower(intakeCommand(true, 0));
            frontMiddle = direction * bumperTransfer;
            backMiddle = direction * bumperTransfer;
            middle = direction * TRANSFER_POWER;
        }

        // A pressed trigger owns the middle transfer paired with that intake.
        // The trigger uses the same deadband as intakeCommand, including when a latch is on.
        if (input.backTrigger > TRIGGER_DEADBAND) {
            frontMiddle = backTransfers; // RT controls maxmft.
        }
        if (input.frontTrigger > TRIGGER_DEADBAND) {
            backMiddle = frontTransfers; // LT controls maxmbt.
        }

        GateCommand gates = stow ? GateCommand.STOW : deploy ? GateCommand.DEPLOY : GateCommand.NONE;
        return new Output(front * INTAKE_POWER1, back * INTAKE_POWER,
                frontTransfers, backTransfers, frontMiddle, backMiddle,
                launcherEnabled ? LAUNCHER_TARGET_RPM : 0, middle, gates);
    }

    private static double intakeTransferPower(double intake) {
        return Math.signum(intake) * TRANSFER_POWER;
    }

    private static double intakeCommand(boolean toggledOn, double trigger) {
        double override = Math.max(0, Math.min(1, trigger));
        // Bumpers latch the intake. Triggers temporarily reverse it without changing
        // the latch, which resumes on release.
        return override > TRIGGER_DEADBAND ? override : toggledOn ? -1 : 0;
    }
}
