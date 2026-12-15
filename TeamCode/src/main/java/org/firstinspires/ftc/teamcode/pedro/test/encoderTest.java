package org.firstinspires.ftc.teamcode.pedro.test;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Const;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.DataStorage;
import org.firstinspires.ftc.teamcode.pedro.Flywheel;
import org.firstinspires.ftc.teamcode.pedro.Turret;

@TeleOp(name = "encoderTest")
public class encoderTest extends OpMode {

    //Pedro Pathing FOllower
    private Follower follower;

    //Manager for Panels Telemetry
    TelemetryManager panelsTelemetry;

    //Angle offset of the robot, used for resetting feild centric during teleop for mechanum drive
    private double angleOffset = 0.0;

    private double turretTargetPosition = 0.0;

    //Whether our turret is on
    boolean turretOn = false;
    //Turret Power
    //This is a multiplier of the turret's maximum speed
    double turretPower = Constants.turretPower;

    //Turret Servo
    private CRServo turretServo;

    // Flywheel for managing PIDF
    Flywheel flywheel = new Flywheel();

    DcMotor transfer;
    DcMotor intake;

    //Reverse mode
    boolean reverse = false;

    //Shooting Mode
    boolean shooting = false;

    double turretStartPosition = Constants.turretStartPosition;

    DcMotorSimple.Direction intakeDirection = Constants.intakeDirection;
    DcMotorSimple.Direction intakeReverseDirection = Constants.otherDirection(Constants.intakeDirection);
    DcMotorSimple.Direction transferDirection = Constants.transferDirection;
    DcMotorSimple.Direction transferReverseDirection = Constants.otherDirection(Constants.transferDirection);

    Turret turret;

    @Override
    public void init() {

        //This makes it so every single data requests happens in a single loop rather than asynchronously increasing clock speed
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        //Initialize pedro pathing follower, panels telemetry, and flywheel
        follower = Constants.create(hardwareMap);
        follower.update();

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        flywheel.init(hardwareMap);

        //hardware initialization
        intake = hardwareMap.get(DcMotor.class, Constants.intake);
        transfer = hardwareMap.get(DcMotor.class, Constants.transfer);
        intake.setDirection(intakeDirection);
        transfer.setDirection(transferDirection);

        turretServo = hardwareMap.get(CRServo.class, "turretServo");

        turret = new Turret();
        turret.init(hardwareMap);
    }

    //At the end of autonomous, we store our position data in this class, and here we set it so our robot knows where it is
    @Override
    public void start() {
        follower.setPose(DataStorage.autonomousEndPose);
    }

    @Override
    public void loop() {

        // Powers are calculated values for the motors based off of the input we provide
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad2.left_stick_y,
                -gamepad2.left_stick_x,
                -gamepad2.right_stick_x,
                follower.pose().heading(),
                -angleOffset
        );

        //if (gamepad1.rightTriggerWasPressed()) {
        //    turretTargetPosition+=0.05*45;
        //} else if (gamepad1.leftTriggerWasPressed()) {
        //    turretTargetPosition-=0.05*45;
        //}
        //if (turretTargetPosition < -45) {
        //    turretTargetPosition = -45.0;
        //} else if (turretTargetPosition > 45.0) {
        //    turretTargetPosition = 45.0;
        //}


        ManualDrive.driveOrHold(follower, powers);

        //Reset Feild Centric
        if (gamepad2.startWasPressed()) {
            angleOffset = follower.pose().heading();
        }

        //toggle turret
        if (gamepad1.aWasPressed()) {
            turretOn = !turretOn;
        }

        //turret power incrementation
        if (gamepad1.rightBumperWasPressed()) {
            turretPower+=0.01;
            if (turretPower>1.0) {
                turretPower = 1.0;
            }
        }
        if (gamepad1.leftBumperWasPressed()) {
            turretPower-=0.01;
            if (turretPower<0.0) {
                turretPower = 0.0;
            }
        }


        //Shooting turns on everything
        shooting = gamepad1.dpad_up;

        //Reverse the intake
        reverse = gamepad2.left_trigger_pressed;

        if (reverse) {
            transfer.setDirection(transferReverseDirection);
            intake.setDirection(intakeReverseDirection);
        } else {
            transfer.setDirection(transferDirection);
            intake.setDirection(intakeDirection);
        }

        //If we are shooting run everything
        if (shooting) {
            transfer.setDirection(transferDirection);
            intake.setDirection(intakeDirection);
            transfer.setPower(1.0);
            intake.setPower(1.0);
        } else {
            //transfer is off if we are not shooting
            transfer.setPower(0.0);
            //driver 2 can use right or left trigger to power intake
            //This also handles the edge case that both triggers are pressed at the same time
            //It will just run in reverse
            intake.setPower(gamepad2.right_trigger_pressed || gamepad2.left_trigger_pressed? 1.0 : 0 );
        }

        //Update movement and flywheel

        Pose pose = follower.pose();
        follower.update();
        flywheel.update(turretOn ? 1.0*turretPower*flywheel.maxOmega : 0.0);
        turretTargetPosition = turret.calculateTarget(pose.x(), pose.y(), pose.heading());
        //if (gamepad1.right_trigger_pressed || gamepad2.right_trigger_pressed) {
        //    turret.update(turretTargetPosition);
        //}

        //Telemetry
        panelsTelemetry.addData("X", pose.x());
        panelsTelemetry.addData("Y", pose.y());
        panelsTelemetry.addData("Heading", pose.heading() * 180 / ( Math.PI));
        panelsTelemetry.addData("Reference angle to goal", turret.getReferenceAngle(pose.x(), pose.y(), pose.heading()) * 180 / Math.PI);
        panelsTelemetry.addData("Turrent Current:", turret.getPosition()  * 180 / (Math.PI));
        panelsTelemetry.addData("Turret Target", turretTargetPosition * 180 / (Math.PI));
        panelsTelemetry.addData("Turret Error", turret.getOffset(turretTargetPosition) * 180 / (Math.PI));
        panelsTelemetry.addData("Turret Power", turret.getPower());
        panelsTelemetry.addData("Target Speed (Ticks Per Second)", flywheel.getTarget());
        panelsTelemetry.addData("Command Speed (Ticks Per Second)", flywheel.getCommand());
        panelsTelemetry.addData("Current Speed (Ticks Per Second)", flywheel.getVelocity());
        panelsTelemetry.addData("flywheel0 Speed", flywheel.getVelocity0());
        panelsTelemetry.addData("flywheel1 Speed", flywheel.getVelocity1());
        panelsTelemetry.addData("Boost", flywheel.getBoost());
        panelsTelemetry.addData("Current Dip", flywheel.getCurrentDip());
        panelsTelemetry.addData("Last Dip", flywheel.getLastDip());
        panelsTelemetry.addData("Shot Count", flywheel.getShotCount());
        panelsTelemetry.addData("Flywheel State", flywheel.getState());
        panelsTelemetry.addData("turretPower", turretPower);
        panelsTelemetry.addData("Shooting", shooting);
        panelsTelemetry.update(telemetry);

    }
}
