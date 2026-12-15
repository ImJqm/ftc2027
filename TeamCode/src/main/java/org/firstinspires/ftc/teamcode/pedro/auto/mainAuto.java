package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.DataStorage;
import org.firstinspires.ftc.teamcode.pedro.Flywheel;
import org.firstinspires.ftc.teamcode.pedro.RobotWebServer;

import java.io.IOException;
import java.util.concurrent.TimeUnit;

@Autonomous(name = "mainAuto")
public class mainAuto extends OpMode {

    //Initialization for Autonomous
    private Follower follower;

    //RobotWebServer server = new RobotWebServer(8096);

    private final PoseFactory poseFactory = PoseFactory.degrees();

    //Starting Position
    private final Pose start = poseFactory.of(56.4631, 8.4813, 270);
    private final Pose shoot = poseFactory.of(56.2323, 22.9885, 270);
    private final Pose park = poseFactory.of(13.7241, 94.4762, 89.9307);
    private final Pose parkControlPoint = poseFactory.of(13.4548, 49.7151, 0);

    private com.pedropathing.paths.Path startShoot;
    private Path shootPark;

    DcMotor transfer;
    DcMotor intake;

    Timer powerUpTimer;

    TelemetryManager panelsTelemetry;

    Timer shootTimer;
    Timer totalTime;

    Servo turretServo;

    Flywheel flywheel = new Flywheel();

    //Tuned Ideal Power
    private double turretPower = Constants.turretPower;

    private double turretStartPosition = Constants.turretStartPosition;

    public mainAuto() throws IOException {

    }


    @Override
    public void init() {

        //Reset the scheduler, initalize the path, initialize the follower, and set the starting pose
        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        initPaths();

        follower.setPose(start);

        //Intialize the hardware
        transfer = hardwareMap.get(DcMotor.class, Constants.transfer);
        intake = hardwareMap.get(DcMotor.class, Constants.intake);
        transfer.setDirection(Constants.transferDirection);
        intake.setDirection(Constants.intakeDirection);

        turretServo = hardwareMap.get(Servo.class, "turretServo");
        turretServo.setPosition(turretStartPosition);

        //Timers for powering up and shooting
        powerUpTimer = new Timer();
        shootTimer = new Timer();
        totalTime = new Timer();

        flywheel.init(hardwareMap);
    }

    //On start we run our auto routine, defined later
    @Override
    public void start() {
        schedule(autoRoutine());
        totalTime.reset();
    }

    // In the loop, we keep our flywheel aligned, update the follower, and execute the tasks
    @Override
    public void loop() {
        turretServo.setPosition(turretStartPosition);
        follower.update();
        Scheduler.execute();
        Pose currPose = follower.pose();
        //server.updateData("Time: " + totalTime.seconds() + "X: " + currPose.x() + " Y:" + currPose.y() + " Heading: " + currPose.heading() + "<br>");

        Pose pose = follower.pose();
        panelsTelemetry.addData("X", pose.x());
        panelsTelemetry.addData("Y", pose.y());
        panelsTelemetry.addData("Heading", pose.heading());
        panelsTelemetry.update(telemetry);
    }

    //When we stop, we store our position in data storage
    @Override
    public void stop() {

        DataStorage.autonomousEndPose = follower.pose();
        Scheduler.reset();
    }

    //We just put all of our paths here
    public void initPaths() {
        startShoot = Paths.line(start, shoot).linear(start, shoot);
        shootPark = Paths.curve(shoot, parkControlPoint, park).tangent();
    }

    //This is our auto routine
    private Command autoRoutine() {
        return sequential(
            follow(follower, startShoot),
            powerUp(),
            shoot(),
            follow(follower, shootPark)
        );
    }

    private Command powerUp() {
        return Command.build()
                //On start we power up the flywheel
                .setStart(() -> {
                    powerUpTimer.reset();
                    flywheel.update(1.0 * turretPower * flywheel.maxOmega);
                })
                //Power up until
                .setExecute(() -> {
                    flywheel.update(1.0 * turretPower * flywheel.maxOmega);
                })
                //2 Seconds have elapsed
                .setDone(() -> {
                    return powerUpTimer.get(TimeUnit.SECONDS) > 2;
                });
    }

    private Command shoot() {
        return Command.build()
                //Keep our flywheel up to speed and turn on transfer and intake
                .setStart(() -> {
                    shootTimer.reset();
                    flywheel.update(1.0 * turretPower * flywheel.maxOmega);
                    transfer.setPower(1.0);
                    intake.setPower(1.0);
                })
                //Keep it up to speed
                .setExecute(() -> {
                    flywheel.update(1.0 * turretPower * flywheel.maxOmega);
                })
                //We are done after 4 seconds
                .setDone(() -> {
                    return shootTimer.get(TimeUnit.SECONDS) > 4;
                })
                //On Finish, turn off the transfer and intake and flywheel
                .setEnd(endCondition -> {
                    transfer.setPower(0.0);
                    intake.setPower(0.0);
                    flywheel.update(0.0);
                });
    }


}
