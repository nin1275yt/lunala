package org.firstinspires.ftc.teamcode.config.lunala;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.seattlesolvers.solverslib.util.InterpLUT;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.PolygonZone;

import org.firstinspires.ftc.teamcode.enums.enums;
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
            lut.add(44, 1000);
            lut.add(50, 1060);
            lut.add(53.5, 1080);
            lut.add(57.5, 1100);
            lut.add(60, 1140);
            lut.add(65, 1140);
            lut.add(73, 1140);
            lut.createLUT();
            return lut;
        }
        public static InterpLUT hoodLUT() {
            InterpLUT lut = new InterpLUT();
            lut.add(0, 0.0);
            lut.add(44, 0.0);
            lut.add(50, 0.3);
            lut.add(53.5, 0.4);
            lut.add(57.5, 0.6);
            lut.add(60, 0.95);
            lut.add(65, 1.0);
            lut.add(73, 1.0);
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
                0.00327,
                0.00042092,
                0.1717
        );
        public static double turret_offset = 0;
        public static double shooter_offset = 0;
        public static InterpLUT shooterLUT() {
            InterpLUT lut = new InterpLUT();
            lut.add(0, idle);
            lut.add(44.0, 1300);
            lut.add(50.0, 1240);
            lut.add(53.5, 1260);
            lut.add(55.5, 1280);
            lut.add(57.0, 1300);
            lut.add(60.5, 1280);
            lut.add(61.5, 1300);
            lut.add(65.5, 1340);
            lut.createLUT();
            return lut;
        }
        public static InterpLUT hoodLUT() {
            InterpLUT lut = new InterpLUT();
            lut.add(0, 0.0);
            lut.add(44.0, 0.2);
            lut.add(50.0, 0.2);
            lut.add(53.5, 0.3);
            lut.add(55.5, 0.3);
            lut.add(57.0, 0.4);
            lut.add(60.5, 0.3);
            lut.add(61.5, 0.5);
            lut.add(65.5, 0.7);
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
        public static double IDLE = 0.78;
        public static double DOWN = 0.05;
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
                new Pose(8.3,86.2,Math.toRadians(0)), // top red
                new Pose(86.5,133.3,Math.toRadians(0)), // top blue
                new Pose(54.9,8.2,Math.toRadians(180)), // bottom red
                new Pose(133.2,55.1,Math.toRadians(180)), // bottom blue
        };
        public static final Pose[] targets = {
                new Pose(57,80), // top red
                new Pose(84,80), // top blue
                new Pose(57,61), // bottom red
                new Pose(84,61), // bottom blue
        };
    }
    @Configurable
    public static class AUTO {
        public static Pose lastPose = null;
        public static enums.ALLIANCE alliance = null;
    }
    @Configurable
    public static class TURRETS {
        public static double CENTER = 0.5;
        public static double PPR = 0.17984509;
        public static double CPR = 17012;
        public static double MIN_CHANGE_DEG = 0.5;
        public static double TOLERANCE_DEG = 15;
        public static double WRAP_MIN_DEG = -180;
        public static double WRAP_MAX_DEG = 180;
        public static double TURRET_POS_PER_SECOND = 0.5;
        public static double servo_Offset = 0.004;
    }
}
