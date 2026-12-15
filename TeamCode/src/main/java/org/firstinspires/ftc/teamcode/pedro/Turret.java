package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Turret {

    private CRServo turretServo;

    private DcMotor encoder;

    private double turretDOF = 45.0;

    public final double ENCODER_TICKS = 8192.0;

    public void init(HardwareMap hardwareMap) {
        turretServo = hardwareMap.get(CRServo.class, "turretServo");
        encoder = hardwareMap.get(DcMotor.class, "lf");
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setPower(double power) {
        turretServo.setPower(0.66*power);
    }

    public double getPosition() {
        return encoder.getCurrentPosition() / ENCODER_TICKS / 4.0 * 2 * Math.PI; //this guy thought getCurrentPosition was an int .-.
    }

    public void update(double targetPosition) {
        //POSITIVE ANGLE -> negative power
        double position = getPosition();
        double offset = targetPosition- position;
        double epsilon = 5.0 / 360.0 * 2*Math.PI; //5 Degree Tolerance
        if (Math.abs(offset) > epsilon) {
            if (offset<0) {
                turretServo.setPower(0.1);
            } else {
                turretServo.setPower(-0.1);
            }
        } else {
            turretServo.setPower(0.0);
        }

    }

    public double calculateTarget(double x, double y, double robotHeading) {
        double backHeading = (robotHeading + Math.PI) % (2 * Math.PI);
        double direction = Math.atan((72-y)/(72-x));
        return direction - backHeading;
        //returns radians
    }

    public double getReferenceAngle(double x, double y, double robotHeading) {
        return Math.atan((72-y)/(72-x));
    }

    public double getOffset(double targetPosition) {
        double position = getPosition();
        return targetPosition - position;
    }

    public double getPower() {
        return turretServo.getPower();
    }
}
