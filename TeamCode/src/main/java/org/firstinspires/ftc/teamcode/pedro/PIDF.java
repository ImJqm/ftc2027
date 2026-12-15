package org.firstinspires.ftc.teamcode.pedro;

public class PIDF {

    private double P;
    private double I;
    private double D;
    private double F;

    private double prevError = 0.0;

    public PIDF(double P, double I, double D, double F) {
        this.P = P;
        this.I = I;
        this.D = D;
        this.F = F;
    }

    public double update(double target, double current, double dt) {
        double error = target - current;

        double p = P*error;


        return 0.0;
    }
}
