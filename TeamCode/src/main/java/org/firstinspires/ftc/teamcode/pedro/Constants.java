package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("LFM");
        c.frontRightName.set("RFM");
        c.backLeftName.set("LBM");
        c.backRightName.set("RBM");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(7.583089513102855);
        c.yPodOffset.set(-2.528317068505475);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.4292202977910234);
                Controller secondaryTranslationalForward = Controller.proportional(0.158585431056199);
                Controller primaryTranslationalLateral = Controller.proportional(0.5862306030484503);
                Controller secondaryTranslationalLateral = Controller.proportional(0.21659654345619417);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013363986842709716));
                c.brake.set(Controller.proportionalFeedforward(0.011359388816303257));

                c.headingFeedback.set(Controller.proportional(5.357896706964047));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05528756683791591, 0.004730078583187762));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10055203102047981, 0.03886602493824499));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001242854050178194, 0.002211978286790158));

                c.maxAchievableForwardVelocity.set(75.09775210787265);
                c.maxAchievableStrafeVelocity.set(60.43203781059291);
                c.naturalForwardDeceleration.set(29.109725742607175);
                c.naturalStrafeDeceleration.set(64.77104419154011);
            }
    );

}