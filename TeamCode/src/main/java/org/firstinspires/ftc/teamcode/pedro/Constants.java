package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fL");
        c.frontRightName.set("fR");
        c.backLeftName.set("bL");
        c.backRightName.set("bR");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-6.065497811385027);
        c.yPodOffset.set(-1.2692990640955648);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.48446444618033774);
        Controller secondaryTranslationalForward = Controller.proportional(0.178996667735219);
        Controller primaryTranslationalLateral = Controller.proportional(1.5132492189856297);
        Controller secondaryTranslationalLateral = Controller.proportional(0.5591051516513612);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.014008692814196949));
        c.brake.set(Controller.proportionalFeedforward(0.011907388892067406));

        c.headingFeedback.set(Controller.proportional(10.443721904488234));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06698645595530844, 0.005938324695654331));

        c.linearBrakeCoefficients.set(Matrix.diag(0.11906972019443199, 0.06095517340062277));
        c.quadraticBrakeCoefficients.set(Matrix.diag(9.440299681157304E-4, 0.0018362073814664444));

        c.maxAchievableForwardVelocity.set(65.74055552487728);
        c.maxAchievableStrafeVelocity.set(48.583511060682966);
        c.naturalForwardDeceleration.set(28.577963513054186);
        c.naturalStrafeDeceleration.set(67.23473681168414);
    });

    public static Follower create(HardwareMap h) {
        PinpointLocalizer localizer = new PinpointLocalizer(h, localizerConfig);
        Mecanum drivetrain = new Mecanum(h, drivetrainConfig);
        return new Follower(
                new GuardedLocalizer(localizer, drivetrain::stop),
                drivetrain,
                new Foresight(foresightConfig)
        );
    }
}