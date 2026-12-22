package org.firstinspires.ftc.teamcode.teamPedroPathing;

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
        c.frontLeftName.set("FrontLeft");
        c.frontRightName.set("FrontRight");
        c.backLeftName.set("RearLeft");
        c.backRightName.set("RearRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.8747707577202264);
        c.yPodOffset.set(0.6471579844557394);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.274718527976886);
            Controller secondaryTranslationalForward = Controller.proportional(0.10150115547319781);
            Controller primaryTranslationalLateral = Controller.proportional(0.44806985986215425);
            Controller secondaryTranslationalLateral = Controller.proportional(0.16554984057190708);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.013970593173532449));
            c.brake.set(Controller.proportionalFeedforward(0.011875004197502582));

            c.headingFeedback.set(Controller.proportional(4.566064897747515));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04085698865438224, 0.012121777594332401));

            c.linearBrakeCoefficients.set(Matrix.diag(0.0368807562524141, 0.06714188049494908));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.002583432361300048, 0.0016909621873313456));

            c.maxAchievableForwardVelocity.set(70.25610712228054);
            c.maxAchievableStrafeVelocity.set(54.12456837771079);
            c.naturalForwardDeceleration.set(30.770711228205982);
            c.naturalStrafeDeceleration.set(65.14687613309644);
        }
    );
}