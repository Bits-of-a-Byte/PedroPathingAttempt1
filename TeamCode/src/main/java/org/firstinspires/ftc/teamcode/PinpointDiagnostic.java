package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Reads Pinpoint directly through the FTC SDK without creating or powering a drivetrain. */
@TeleOp(name = "Pinpoint Diagnostic (No Motors)", group = "Diagnostics")
public class PinpointDiagnostic extends OpMode {
    private GoBildaPinpointDriver pinpoint;
    private String hardwareName;
    private String initializationError;
    private int deviceId;
    private int firmwareVersion;

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(100);
        hardwareName = Constants.localizerConfig.name.get();
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, hardwareName);
        } catch (IllegalArgumentException exception) {
            initializationError = "HardwareMap lookup failed: " + exception.getMessage();
            report();
            return;
        }

        try {
            deviceId = pinpoint.getDeviceID();
            firmwareVersion = pinpoint.getDeviceVersion();
            pinpoint.setOffsets(Constants.localizerConfig.xPodOffset.get(),
                    Constants.localizerConfig.yPodOffset.get(),
                    Constants.localizerConfig.offsetUnits.get());
            if (Constants.localizerConfig.ticksPerUnit.get().isPresent()) {
                pinpoint.setEncoderResolution(Constants.localizerConfig.ticksPerUnit.get().getAsDouble(),
                        Constants.localizerConfig.encoderResolutionUnit.get());
            } else {
                pinpoint.setEncoderResolution(Constants.localizerConfig.podType.get());
            }
            pinpoint.setEncoderDirections(Constants.localizerConfig.xPodDirection.get(),
                    Constants.localizerConfig.yPodDirection.get());
            pinpoint.resetPosAndIMU();
        } catch (RuntimeException exception) {
            initializationError = "Pinpoint initialization failed: " + exception.getMessage();
        }
        report();
    }

    @Override
    public void init_loop() {
        report();
    }

    @Override
    public void loop() {
        report();
    }

    private void report() {
        telemetry.addData("HardwareMap name", hardwareName);
        telemetry.addData("HardwareMap entry found", pinpoint != null);
        if (initializationError != null) {
            telemetry.addData("Error", initializationError);
            telemetry.addLine("Check the ACTIVE configuration, Expansion Hub, I2C port, and goBILDA Pinpoint device type.");
            for (GoBildaPinpointDriver device : hardwareMap.getAll(GoBildaPinpointDriver.class)) {
                telemetry.addData("Configured Pinpoint", hardwareMap.getNamesOf(device));
            }
            telemetry.update();
            return;
        }

        telemetry.addData("Connection", pinpoint.getConnectionInfo());
        telemetry.addData("Device ID", deviceId);
        telemetry.addData("Firmware version", firmwareVersion);
        try {
            pinpoint.update();
            telemetry.addData("Status", pinpoint.getDeviceStatus());
            telemetry.addData("X encoder ticks", pinpoint.getEncoderX());
            telemetry.addData("Y encoder ticks", pinpoint.getEncoderY());
            telemetry.addData("X (in)", "%.3f", pinpoint.getPosX(DistanceUnit.INCH));
            telemetry.addData("Y (in)", "%.3f", pinpoint.getPosY(DistanceUnit.INCH));
            telemetry.addData("Heading (deg)", "%.2f", pinpoint.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Device loop time (us)", pinpoint.getLoopTime());
            telemetry.addData("Device frequency (Hz)", "%.0f", pinpoint.getFrequency());
            if (deviceId <= 0 || firmwareVersion <= 0) {
                telemetry.addLine("No valid identity/version read. A configured entry alone does not prove I2C communication.");
            }
            telemetry.addLine("Keep stationary until READY, then push forward, left, and rotate by hand.");
            telemetry.addLine("Read this telemetry on the DRIVER STATION; no AutoTune page is needed.");
        } catch (RuntimeException exception) {
            telemetry.addData("Read error", exception.getClass().getSimpleName() + ": " + exception.getMessage());
        }
        telemetry.update();
    }
}
