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

    public static final Boolean aim = false;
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
        c.xPodOffset.set(-5.8484205110805245);
        c.yPodOffset.set(-0.3484009570024145);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3343797931936742);
                Controller secondaryTranslationalForward = Controller.proportional(0.12354439879243406);
                Controller primaryTranslationalLateral = Controller.proportional(0.47312390676042154);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1748066414443542);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014002402779515937));
                c.brake.set(Controller.proportionalFeedforward(0.011902042362588546));

                c.headingFeedback.set(Controller.proportional(5.0511735670717));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05792154411182373, 0.0035667394904154116));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08393783623486487, 0.08261539724041893));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014853960023756187, 0.0011025215551280756));

                c.maxAchievableForwardVelocity.set(70.84853809088916);
                c.maxAchievableStrafeVelocity.set(56.804451687581796);
                c.naturalForwardDeceleration.set(41.17920942153292);
                c.naturalStrafeDeceleration.set(65.08484860212845);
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