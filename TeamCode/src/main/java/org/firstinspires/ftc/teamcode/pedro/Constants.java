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



    // new
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("LFM");
        c.frontRightName.set("RFM");
        c.backLeftName.set("LBM");
        c.backRightName.set("RBM");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(2.3594429737000953);
        c.yPodOffset.set(-3.4221492977592893);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3738743873391713);
                Controller secondaryTranslationalForward = Controller.proportional(0.13813659601420364);
                Controller primaryTranslationalLateral = Controller.proportional(0.4900199107505509);
                Controller secondaryTranslationalLateral = Controller.proportional(0.18104926344916553);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.015693636081231165));
                c.brake.set(Controller.proportionalFeedforward(0.01333959066904649));

                c.headingFeedback.set(Controller.proportional(4.94254951118856));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.050831751508171825, 0.0049270392229495506));

                c.linearBrakeCoefficients.set(Matrix.diag(0.06490764671442611, 0.05752248760561488));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002065307497493411, 0.0017282156600296793));

                c.maxAchievableForwardVelocity.set(69.47249675700576);
                c.maxAchievableStrafeVelocity.set(55.04429838830538);
                c.naturalForwardDeceleration.set(52.75794829520497);
                c.naturalStrafeDeceleration.set(81.49547019043334);
                c.parametricTConstraint.set(0.1);
                c.timeoutConstraint.set(500.0);
            }
    );

}