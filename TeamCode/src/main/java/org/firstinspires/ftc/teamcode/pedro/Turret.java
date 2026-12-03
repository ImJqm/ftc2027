package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Turret {

    private CRServo turretServo;

    private DcMotor encoder;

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
        return encoder.getCurrentPosition() / ENCODER_TICKS / 4.0 * 360.0; //this guy thought getCurrentPosition was an int .-.
    }
}
