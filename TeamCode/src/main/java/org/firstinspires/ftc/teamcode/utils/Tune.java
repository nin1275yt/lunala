package org.firstinspires.ftc.teamcode.utils;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class Tune {
    public static class PIDF {
        public double P;
        public double I;
        public double D;
        public double F;

        public PIDF(double P, double I, double D, double F) {
            this.P = P;
            this.I = I;
            this.D = D;
            this.F = F;
        }
    }
    public static class PID {
        public double P;
        public double I;
        public double D;

        public PID(double P, double I, double D) {
            this.P = P;
            this.I = I;
            this.D = D;
        }
    }
    public static class ShooterCoefficients {
        public double kP, kV, kS;
        public ShooterCoefficients(double kP, double kV, double kS) {
            this.kP = kP;
            this.kV = kV;
            this.kS = kS;
        }
    }
}
