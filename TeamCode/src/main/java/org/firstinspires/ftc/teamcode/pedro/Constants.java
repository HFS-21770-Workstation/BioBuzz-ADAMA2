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
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("bl");
        c.backRightName.set("br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.6061392506276528);
        c.yPodOffset.set(-1.423443621537817);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(

            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2982848485178572);
                Controller secondaryTranslationalForward = Controller.proportional(0.11020828120940439);
                Controller primaryTranslationalLateral = Controller.proportional(0.4423086502091523);
                Controller secondaryTranslationalLateral = Controller.proportional(0.16342122754747995);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01683514434347674));
                c.brake.set(Controller.proportionalFeedforward(0.014309872691955229));

                c.headingFeedback.set(Controller.proportional(5.267694165338093));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04840890000057322, 0.006446081970799821));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07462673001289759, 0.03804733917109554));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001206753393460958, 0.0018499490245177362));

                c.maxAchievableForwardVelocity.set(63.58708511979391);
                c.maxAchievableStrafeVelocity.set(50.3740884003089);
                c.naturalForwardDeceleration.set(46.140474479074065);
                c.naturalStrafeDeceleration.set(74.56216129153765);


        }
    );


}