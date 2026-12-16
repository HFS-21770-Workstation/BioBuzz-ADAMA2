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
        // OLD tuned values (re-tuning Pedro):
        // c.xPodOffset.set(0.6061392506276528);
        // c.yPodOffset.set(-1.423443621537817);
        c.xPodOffset.set(-5.311003557340366);
        c.yPodOffset.set(2.3929016233429197);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(

            c -> {
                // OLD tuned values (re-tuning Pedro):
                // Controller primaryTranslationalForward = Controller.proportional(0.2982848485178572);
                // Controller secondaryTranslationalForward = Controller.proportional(0.11020828120940439);
                // Controller primaryTranslationalLateral = Controller.proportional(0.4423086502091523);
                // Controller secondaryTranslationalLateral = Controller.proportional(0.16342122754747995);

                // c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                // c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                // c.coast.set(Controller.proportionalFeedforward(0.01683514434347674));
                // c.brake.set(Controller.proportionalFeedforward(0.014309872691955229));

                // c.headingFeedback.set(Controller.proportional(5.267694165338093));
                // c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04840890000057322, 0.006446081970799821));

                // c.linearBrakeCoefficients.set(Matrix.diag(0.07462673001289759, 0.03804733917109554));
                // c.quadraticBrakeCoefficients.set(Matrix.diag(0.001206753393460958, 0.0018499490245177362));

                // c.maxAchievableForwardVelocity.set(63.58708511979391);
                // c.maxAchievableStrafeVelocity.set(50.3740884003089);
                // c.naturalForwardDeceleration.set(46.140474479074065);
                // c.naturalStrafeDeceleration.set(74.56216129153765);

                Controller primaryTranslationalForward = Controller.proportional(0.30773536935860185);
                Controller secondaryTranslationalForward = Controller.proportional(0.11369999613749188);
                Controller primaryTranslationalLateral = Controller.proportional(0.4594177872907386);
                Controller secondaryTranslationalLateral = Controller.proportional(0.16974259653456364);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01469431636628368));
                c.brake.set(Controller.proportionalFeedforward(0.012490168911341127));

                c.headingFeedback.set(Controller.proportional(4.485585603734339));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04809308826437148, 0.00657668388466933));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0845750566449034, 0.04346161841027131));
                c.quadraticBrakeCoefficients.set(Matrix.diag(9.796372794558458E-4, 0.0018581544883306223));

                c.maxAchievableForwardVelocity.set(67.97621565634556);
                c.maxAchievableStrafeVelocity.set(54.427325469123375);
                c.naturalForwardDeceleration.set(26.879005351289404);
                c.naturalStrafeDeceleration.set(57.94270422783555);

        }
    );


}