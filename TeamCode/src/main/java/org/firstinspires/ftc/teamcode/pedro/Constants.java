package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.nio.file.Path;

public class Constants {

    //OpMode Constants
    public static final String intake = "transfer1";
    public static final DcMotorSimple.Direction intakeDirection = DcMotorSimple.Direction.FORWARD;
    public static final String transfer = "transfer0";
    public static final DcMotorSimple.Direction transferDirection = DcMotorSimple.Direction.REVERSE;

    public static final String behindFlywheel = "flywheel0";
    public static final DcMotorSimple.Direction behindDirection = DcMotorSimple.Direction.REVERSE;
    public static final String infrontFlywheel = "flywheel1";
    public static final DcMotorSimple.Direction infrontDirection = DcMotorSimple.Direction.FORWARD;
    public static final Double turretPower = 0.448;
    public static final Double turretStartPosition = 0.17;


    //Pedro Constants
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.frontRightName.set("rf");
        c.backLeftName.set("lr");
        c.backRightName.set("rr");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });


    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-3.370086189330094);
        c.yPodOffset.set(-4.067919873815822);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.26936181471079057);
                Controller secondaryTranslationalForward = Controller.proportional(0.09952199305539014);
                Controller primaryTranslationalLateral = Controller.proportional(0.42130920522675186);
                Controller secondaryTranslationalLateral = Controller.proportional(0.15566249374198715);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013964654590685));
                c.brake.set(Controller.proportionalFeedforward(0.011869956402082249));

                c.headingFeedback.set(Controller.proportional(4.080939846079122));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.053628328774974185, 0.004631581169667332));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07355246923248317, 0.03842833156984865));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015980255012701485, 0.0023859054050844853));

                c.maxAchievableForwardVelocity.set(70.04569749280236);
                c.maxAchievableStrafeVelocity.set(55.957732305778265);
                c.naturalForwardDeceleration.set(33.53617300405792);
                c.naturalStrafeDeceleration.set(67.57708627695305);
            }
    );
    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);

        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static DcMotorSimple.Direction otherDirection (DcMotorSimple.Direction direction) {
        return (direction == DcMotorSimple.Direction.FORWARD ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
    }
}