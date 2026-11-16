package org.firstinspires.ftc.teamcode;

/** Gamepad 2 mechanism decisions, separate from hardware so overrides can be tested. */
final class OperatorControls {
    static final double INTAKE_POWER = 1.0;
    static final double TRANSFER_POWER = 1.0;
    static final double LAUNCHER_POWER = 0.8;
    private static final double TRIGGER_DEADBAND = 0.05;

    enum GateCommand { NONE, DEPLOY, STOW }

    static final class Input {
        boolean frontBumper, backBumper;
        double frontTrigger, backTrigger;
        boolean toggleLauncher, feed, stopAll;
        boolean deployGates, stowGates;
    }

    static final class Output {
        final double frontIntake, backIntake;
        final double frontTransfers, backTransfers;
        final double launcher, middleTransfer;
        final GateCommand gates;

        Output(double frontIntake, double backIntake, double frontTransfers,
               double backTransfers, double launcher, double middleTransfer, GateCommand gates) {
            this.frontIntake = frontIntake;
            this.backIntake = backIntake;
            this.frontTransfers = frontTransfers;
            this.backTransfers = backTransfers;
            this.launcher = launcher;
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
        GateCommand gates = stow ? GateCommand.STOW : deploy ? GateCommand.DEPLOY : GateCommand.NONE;
        return new Output(front * INTAKE_POWER, back * INTAKE_POWER,
                front * TRANSFER_POWER, back * TRANSFER_POWER,
                launcherEnabled ? LAUNCHER_POWER : 0,
                launcherEnabled && input.feed ? TRANSFER_POWER : 0, gates);
    }

    private static double intakeCommand(boolean toggledOn, double trigger) {
        double override = Math.max(0, Math.min(1, trigger));
        // Bumpers latch the former reverse direction. Triggers temporarily force the
        // opposite direction without changing the latch, which resumes on release.
        return override > TRIGGER_DEADBAND ? override : toggledOn ? -1 : 0;
    }
}
