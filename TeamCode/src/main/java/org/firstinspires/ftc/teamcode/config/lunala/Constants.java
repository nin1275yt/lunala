package org.firstinspires.ftc.teamcode.config.lunala;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.seattlesolvers.solverslib.util.InterpLUT;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;

import org.firstinspires.ftc.teamcode.utils.Tune;

public class Constants {
    @Configurable
    public static class LED {
        public static double INIT = 1;
        public static double FULL = 0.72;
        public static double ERROR = 0.279;
        public static double REVVING = 0.388;
        public static double READY = 1;
        public static double IDLE = 0.612;
    }

    @Configurable
    public static class POLLEN {
        public static Tune.ShooterCoefficients tune = new Tune.ShooterCoefficients(
                0.00786,
                0.00046905,
                0.1344
        );
        public static double turret_offset = 0;
        public static double shooter_offset = 0;
        public static InterpLUT shooterLUT() {
            InterpLUT lut = new InterpLUT();
            lut.add(0, idle);
            lut.add(40, 1020);
            lut.add(45, 1040);
            lut.add(50, 1070);
            lut.add(53, 1100);
            lut.add(76.5, 1140);
            lut.add(94, 1210);
            lut.createLUT();
            return lut;
        }
        public static InterpLUT hoodLUT() {
            InterpLUT lut = new InterpLUT();
            lut.add(0, 0.0);
            lut.add(40, 0.0);
            lut.add(45, 0.1);
            lut.add(50, 0.5);
            lut.add(53, 0.6);
            lut.add(76.5, 0.8);
            lut.add(94, 1);
            lut.createLUT();
            return lut;
        }
        public static double[] hoodRange = {
                0,
                0.35
        };
        public static double idle = 600;
    }

    @Configurable
    public static class NECTAR {
        public static Tune.ShooterCoefficients tune = new Tune.ShooterCoefficients(
                0,
                0,
                0
        );
        public static double turret_offset = 0;
        public static double shooter_offset = 0;
        public static InterpLUT shooterLUT() {
            InterpLUT lut = new InterpLUT();
            lut.add(0, idle);
            lut.add(0001, idle);
            lut.add(0002, idle);
            lut.add(0003, idle);
            lut.add(0004, idle);
            lut.add(0005, idle);
            lut.createLUT();
            return lut;
        }
        public static InterpLUT hoodLUT() {
            InterpLUT lut = new InterpLUT();
            lut.add(0, 0.0);
            lut.add(0001, 0.0);
            lut.add(0002, 0.0);
            lut.add(0003, 0.0);
            lut.add(0004, 0.0);
            lut.add(0005, 0.0);
            lut.createLUT();
            return lut;
        }
        public static double[] hoodRange = {
                0,
                0.395
        };
        public static double idle = 600;
    }
    @Configurable
    public static class SHOOTERS {
        public static double tolerence = 60;
        public static double hoodK = 0.0001;
    }
    @Configurable
    public static class FLOWER {
        public static double[] range = {
                0,
                0.5
        };
        public static double INIT = 1;
        public static double IDLE = 0.5;
        public static double DOWN = 0;
    }
    @Configurable
    public static class STOPPER {
        public static double[] range = {
                0,
                0.5
        };
        public static double OPEN = 0;
        public static double CLOSE = 1;
    }
    @Configurable
    public static class TELEOP {
        public static boolean alwaysAlignTurret = true;
        public static boolean alwaysAlignShooter = false;
        public static boolean pollenOnly = true;
    }
    @Configurable
    public static class POSES {
        public static final PolygonZone BOTTOM_ZONE = new PolygonZone(new Point(70.5, 35), 141, 70);
        public static final Pose[] startPoses = {
                new Pose(7.8,132.4,Math.toRadians(270)), // top red
                new Pose(85.4,133.5,Math.toRadians(0)), // top blue
                new Pose(55.8,7.8,Math.toRadians(180)), // bottom red
                new Pose(133.7,9,Math.toRadians(90)), // bottom blue
        };
        public static final Pose[] targets = {
                new Pose(70,80), // top red
                new Pose(80,80), // top blue
                new Pose(70,61), // bottom red
                new Pose(80 ,61), // bottom blue
        };
    }
    @Configurable
    public static class AUTO {
        public static Pose lastPose = null;
    }
    @Configurable
    public static class TURRETS {
        public static double MIN_CHANGE_DEG = 0.5;
        public static double WRAP_MIN_DEG = -180;
        public static double WRAP_MAX_DEG = 180;
    }
}
