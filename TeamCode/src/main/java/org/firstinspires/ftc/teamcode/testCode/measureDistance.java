package org.firstinspires.ftc.teamcode.testCode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.lunala.Constants;
import org.firstinspires.ftc.teamcode.subsystems.TurretSS;
import org.firstinspires.ftc.teamcode.utils.Caching;
import org.firstinspires.ftc.teamcode.utils.Combined;
import org.firstinspires.ftc.teamcode.utils.ShooterCoefficients;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.utils.Tune;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;
import java.util.TreeMap;

@Configurable
@TeleOp(name = "measure distance", group = "test_35707")
public class measureDistance extends LinearOpMode {
    public static double velo = 900;
    public static double pos = 0;
    public static boolean shoot = false;
    public static boolean pollen = true;
    public static boolean nectar = false;
    public static double tolerence = 28, settleMs = 30;
    public static double veloStep = 20, hoodStep = 0.05;
    public static double fineVeloStep = 5, fineHoodStep = 0.01;
    public static double maxVelo = 1400;
    public static double distanceTolerance = 1;
    public static int targetIndex = 1;
    private long readyP = 0, readyN = 0;
    private int scored = 0, trials = 0;
    private double trialDistance = Double.NaN, trialVelo = Double.NaN, trialHood = Double.NaN;
    private boolean trialPollen, trialNectar;
    private int trialTarget = -1;
    private String message = "", saved = "";
    private final TreeMap<Double, double[]> pollenPoints = new TreeMap<>(), nectarPoints = new TreeMap<>();
    private File log;

    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        int start = Math.max(0, Math.min(Constants.POSES.startPoses.length - 1, targetIndex));
        follower.setPose(Constants.POSES.startPoses[start]);
        Combined.CombinedServo turretP = new Combined.CombinedServo(new Caching.CachingServo(hardwareMap.get(Servo.class, "turretP1")), new Caching.CachingServo(hardwareMap.get(Servo.class, "turretP2"))); // 2x axon mini
        Combined.CombinedServo turretN = new Combined.CombinedServo(new Caching.CachingServo(hardwareMap.get(Servo.class, "turretN1")), new Caching.CachingServo(hardwareMap.get(Servo.class, "turretN2"))); // 2x axon mini
        TurretSS pollenTS = new TurretSS(follower, turretP, hardwareMap.get(DcMotor.class, "leftRear"), -4.58, 0, 0);
        TurretSS nectarTS = new TurretSS(follower, turretN, hardwareMap.get(DcMotor.class, "rightRear"), 3.53, 0, 0);
        DcMotorEx shooterP = hardwareMap.get(DcMotorEx.class, "shooterP");
        DcMotorEx shooterN = hardwareMap.get(DcMotorEx.class, "shooterN");
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        Servo hoodP = hardwareMap.get(Servo.class, "hoodP");
        Servo hoodN = hardwareMap.get(Servo.class, "hoodN");
        shooterP.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterP.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterN.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterP.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterN.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterP.setPower(0);
        shooterN.setPower(0);
        hoodP.scaleRange(Constants.POLLEN.hoodRange[0], Constants.POLLEN.hoodRange[1]);
        hoodN.scaleRange(Constants.NECTAR.hoodRange[0], Constants.NECTAR.hoodRange[1]);
        hoodP.setPosition(0);
        hoodN.setPosition(0);
        shoot = false;
        log = AppUtil.getInstance().getSettingsFile("shooterCalibration_" + System.currentTimeMillis() + ".csv");
        append("type,shooter,distance,velocity,hood,scored,total\n");
        waitForStart();
        if (isStopRequested()) return;
        try {
            while (opModeIsActive()) {
                // drive
                follower.manual(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
                follower.update();
                int index = Math.max(0, Math.min(Constants.POSES.targets.length - 1, targetIndex));
                Pose target = Constants.POSES.targets[index];
                pollenTS.align(target);
                nectarTS.align(target);
                pollenTS.update(follower);
                nectarTS.update(follower);
                // controls
                if (gamepad1.aWasPressed()) shoot = !shoot;
                double vStep = gamepad1.left_bumper ? fineVeloStep : veloStep;
                double hStep = gamepad1.left_bumper ? fineHoodStep : hoodStep;
                if (gamepad1.dpadUpWasPressed()) velo += vStep;
                if (gamepad1.dpadDownWasPressed()) velo -= vStep;
                if (gamepad1.dpadRightWasPressed()) pos += hStep;
                if (gamepad1.dpadLeftWasPressed()) pos -= hStep;
                velo = Double.isFinite(velo) ? Math.max(0, Math.min(maxVelo, velo)) : 0;
                pos = Double.isFinite(pos) ? Math.max(0, Math.min(1, pos)) : 0;
                double distanceP = getDistance(target, follower, -4.58, 0) + Constants.POLLEN.shooter_offset;
                double distanceN = getDistance(target, follower, 3.53, 0) + Constants.NECTAR.shooter_offset;
                double distance = pollen ? distanceP : distanceN;
                boolean selected = pollen != nectar;
                // reset statistics when settings change
                if (velo != trialVelo || pos != trialHood || pollen != trialPollen || nectar != trialNectar || index != trialTarget || !Double.isFinite(trialDistance) || Math.abs(distance - trialDistance) > distanceTolerance || gamepad2.leftBumperWasPressed()) {
                    scored = trials = 0;
                    trialDistance = distance;
                    trialVelo = velo;
                    trialHood = pos;
                    trialPollen = pollen;
                    trialNectar = nectar;
                    trialTarget = index;
                    readyP = readyN = 0;
                }
                // raw shooter control
                double targetP = shoot && pollen ? velo : 0;
                double targetN = shoot && nectar ? velo : 0;
                double currentP = shooterP.getVelocity();
                double currentN = shooterN.getVelocity();
                updateShooter(targetP, currentP, shooterP, Constants.POLLEN.tune);
                updateShooter(targetN, currentN, shooterN, Constants.NECTAR.tune);
                hoodP.setPosition(pos);
                hoodN.setPosition(pos);
                readyP = readySince(targetP, currentP, readyP);
                readyN = readySince(targetN, currentN, readyN);
                boolean pollenReady = readyP != 0 && System.nanoTime() - readyP >= settleMs * 1e6;
                boolean nectarReady = readyN != 0 && System.nanoTime() - readyN >= settleMs * 1e6;
                boolean ready = (pollen || nectar) && (!pollen || (pollenReady && "ALIGNED".equals(pollenTS.getStatus().name()))) && (!nectar || (nectarReady && "ALIGNED".equals(nectarTS.getStatus().name())));
                // feed
                double power = 0;
                if (gamepad1.right_trigger_pressed) power = -1;
                else if (gamepad1.left_trigger_pressed || (gamepad1.right_bumper && ready)) power = 1;
                intake.setPower(power);
                transfer.setPower(power);
                // record trial
                int result = -1;
                if (gamepad2.aWasPressed()) result = 0;
                else if (gamepad2.bWasPressed()) result = 1;
                else if (gamepad2.xWasPressed()) result = 2;
                else if (gamepad2.yWasPressed()) result = 3;
                if (result >= 0 && selected && Double.isFinite(trialDistance)) {
                    scored += result;
                    trials++;
                    append(String.format(Locale.US, "trial,%s,%.3f,%.3f,%.4f,%d,3\n", pollen ? "POLLEN" : "NECTAR", trialDistance, velo, pos, result));
                }
                if (gamepad2.rightBumperWasPressed()) {
                    if (selected && trials > 0 && Double.isFinite(trialDistance)) {
                        double d = Math.round(trialDistance * 10) / 10.0;
                        (pollen ? pollenPoints : nectarPoints).put(d, new double[]{velo, pos});
                        saved = String.format(Locale.US, "Velocity: lut.add(%.1f, %.1f);\nHood: lut.add(%.1f, %.3f);", d, velo, d, pos);
                        append(String.format(Locale.US, "saved,%s,%.3f,%.3f,%.4f,%d,%d\n", pollen ? "POLLEN" : "NECTAR", d, velo, pos, scored, trials * 3));
                    } else message = "Select one shooter and record a trial first";
                }
                // telemetry
                telemetry.addData("shooter", selected ? (pollen ? "POLLEN" : "NECTAR") : "Select one shooter for calibration");
                telemetry.addData("pollen distance", "%.2f inches", distanceP);
                telemetry.addData("nectar distance", "%.2f inches", distanceN);
                telemetry.addData("target velo", velo);
                telemetry.addData("hood", pos);
                telemetry.addData("pollen velo", currentP);
                telemetry.addData("nectar velo", currentN);
                telemetry.addData("pollen power", shooterP.getPower());
                telemetry.addData("nectar power", shooterN.getPower());
                telemetry.addData("ready", ready);
                telemetry.addData("accuracy", "%d/%d (%.1f%%)", scored, trials * 3, trials == 0 ? 0 : 100.0 * scored / (trials * 3));
                telemetry.addData("saved points", pollenPoints.size() + nectarPoints.size());
                telemetry.addData("last saved", saved);
                telemetry.addData("Pollen LUT", getLUT(pollenPoints));
                telemetry.addData("Nectar LUT", getLUT(nectarPoints));
                telemetry.addData("CSV", log.getAbsolutePath());
                telemetry.addData("message", message);
                telemetry.update();
            }
        } finally {
            shooterP.setPower(0);
            shooterN.setPower(0);
            intake.setPower(0);
            transfer.setPower(0);
            shoot = false;
        }
    }
    private double getDistance(Pose target, Follower follower, double offsetX, double offsetY) {
        Pose robot = follower.pose();
        double heading = robot.heading();
        double x = robot.x() + offsetX * Math.cos(heading) - offsetY * Math.sin(heading);
        double y = robot.y() + offsetX * Math.sin(heading) + offsetY * Math.cos(heading);
        return Math.hypot(target.x() - x, target.y() - y);
    }
    public void updateShooter(double targetVel, double currentVel, DcMotorEx motor, Tune.ShooterCoefficients pid) {
        if (targetVel <= 0 || !Double.isFinite(currentVel)) {
            motor.setPower(0);
            return;
        }
        double error = targetVel - currentVel;
        double power = pid.kV * targetVel + pid.kS + pid.kP * error;
        motor.setPower(Double.isFinite(power) ? Math.max(0, Math.min(1, power)) : 0);
    }
    private long readySince(double target, double current, long since) {
        if (target <= 0 || !Double.isFinite(current) || Math.abs(target - current) > tolerence) return 0;
        return since == 0 ? System.nanoTime() : since;
    }
    private void append(String line) {
        try (FileWriter writer = new FileWriter(log, true)) {
            writer.write(line);
            message = "CSV saved";
        } catch (IOException e) {
            message = "CSV error: " + e.getMessage();
        }
    }
    private String getLUT(TreeMap<Double, double[]> points) {
        StringBuilder velo = new StringBuilder("\nVelocity:\n"), hood = new StringBuilder("Hood:\n");
        points.forEach((d, p) -> {
            velo.append(String.format(Locale.US, "lut.add(%.1f, %.1f);\n", d, p[0]));
            hood.append(String.format(Locale.US, "lut.add(%.1f, %.3f);\n", d, p[1]));
        });
        return velo.append(hood).toString();
    }
}
