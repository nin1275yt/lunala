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
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.BufferedWriter;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utils.Tune;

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
    public static double dipThreshold = 60;
    public static double recoveryTimeout = 2000;
    public static double maxVelo = 1400;
    public static int targetIndex = 2;
    private long readyP = 0, readyN = 0;
    private double lastTargetP = Double.NaN, lastTargetN = Double.NaN;
    private String message = "", saved = "";
    private final TreeMap<Double, double[]> pollenPoints = new TreeMap<>(), nectarPoints = new TreeMap<>();
    private File log, samples, events;
    private BufferedWriter sampleWriter, eventWriter, pointWriter;
    private long startNs, lastFlush;
    private double lastPowerP, lastPowerN;
    private final Dip pollenDip = new Dip(), nectarDip = new Dip();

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
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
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
        String session = "shooterCalibration_" + System.currentTimeMillis();
        log = AppUtil.getInstance().getSettingsFile(session + "_points.csv");
        samples = AppUtil.getInstance().getSettingsFile(session + "_samples.csv");
        events = AppUtil.getInstance().getSettingsFile(session + "_events.csv");
        waitForStart();
        if (isStopRequested()) return;
        try (BufferedWriter sw = new BufferedWriter(new FileWriter(samples));
             BufferedWriter ew = new BufferedWriter(new FileWriter(events));
             BufferedWriter pw = new BufferedWriter(new FileWriter(log))) {
            sampleWriter = sw;
            eventWriter = ew;
            pointWriter = pw;
            sw.write("ms,x,y,heading_deg,target_index,target_x,target_y,shoot,pollen,nectar,feed,trigger,battery_v,distance_p,distance_n,hood_p,hood_n,hood_scaled_p,hood_scaled_n,target_p,target_n,velocity_p,velocity_n,power_p,power_n,amps_p,amps_n,encoder_p,encoder_n,kp_p,kv_p,ks_p,kp_n,kv_n,ks_n,turret_p,turret_n,aim_relative_p_deg,aim_relative_n_deg,ready_p,ready_n,dip_p,dip_n,intake_amps,transfer_amps,intake_velocity,transfer_velocity,drive_forward,drive_strafe,drive_turn\n");
            ew.write("ms,shooter,event,target,velocity,depth,recovery_ms\n");
            pw.write("ms,shooter,raw_distance,distance,velocity,hood,heading_deg,aim_relative_deg,target_index,actual_velocity,battery_v\n");
            startNs = System.nanoTime();
            lastFlush = startNs;
            while (opModeIsActive()) {
                // drive
                follower.manual(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
                follower.update();
                int index = Math.max(0, Math.min(Constants.POSES.targets.length - 1, targetIndex));
                Pose target = Constants.POSES.targets[index];
                pollenTS.align(target);
                //nectarTS.align(target);
                pollenTS.update(follower);
                //nectarTS.update(follower);
                // controls
                if (gamepad1.aWasPressed()) shoot = !shoot;
                velo = Double.isFinite(velo) ? Math.max(0, Math.min(maxVelo, velo)) : 0;
                pos = Double.isFinite(pos) ? Math.max(0, Math.min(1, pos)) : 0;
                double distanceP = getDistance(target, follower, -4.58, 0) + Constants.POLLEN.shooter_offset;
                double distanceN = getDistance(target, follower, 3.53, 0) + Constants.NECTAR.shooter_offset;
                double distance = pollen ? distanceP : distanceN;
                boolean selected = pollen != nectar;
                // raw shooter control
                double targetP = shoot && pollen ? velo : 0;
                double targetN = shoot && nectar ? velo : 0;
                if (targetP != lastTargetP) readyP = 0;
                if (targetN != lastTargetN) readyN = 0;
                lastTargetP = targetP;
                lastTargetN = targetN;
                double currentP = shooterP.getVelocity();
                double currentN = shooterN.getVelocity();
                lastPowerP = updateShooter(targetP, currentP, shooterP, Constants.POLLEN.tune, lastPowerP);
                lastPowerN = updateShooter(targetN, currentN, shooterN, Constants.NECTAR.tune, lastPowerN);
                hoodP.setPosition(pos);
                hoodN.setPosition(pos);
                readyP = readySince(targetP, currentP, readyP);
                readyN = readySince(targetN, currentN, readyN);
                boolean pollenReady = readyP != 0 && System.nanoTime() - readyP >= settleMs * 1e6;
                boolean nectarReady = readyN != 0 && System.nanoTime() - readyN >= settleMs * 1e6;
                boolean ready = (pollen || nectar) && (!pollen || (pollenReady && "ALIGNED".equals(pollenTS.getStatus().name()))) && (!nectar || (nectarReady && "ALIGNED".equals(nectarTS.getStatus().name())));
                // feed
                double power = gamepad1.right_trigger_pressed ? 1 : 0;
                intake.setPower(power);
                transfer.setPower(power);
                double ms = (System.nanoTime() - startNs) / 1e6;
                double battery = getVoltage();
                Pose robot = follower.pose();
                double aimP = getAngle(target, robot, -4.58, 0);
                double aimN = getAngle(target, robot, 3.53, 0);
                pollenDip.update(ms, "POLLEN", targetP, currentP, pollenReady, power > 0);
                nectarDip.update(ms, "NECTAR", targetN, currentN, nectarReady, power > 0);
                // log every loop
                sampleWriter.write(row(ms, robot.x(), robot.y(), Math.toDegrees(robot.heading()), index, target.x(), target.y(), shoot, pollen, nectar, power, gamepad1.right_trigger, battery,
                        distanceP, distanceN, hoodP.getPosition(), hoodN.getPosition(),
                        Constants.POLLEN.hoodRange[0] + pos * (Constants.POLLEN.hoodRange[1] - Constants.POLLEN.hoodRange[0]),
                        Constants.NECTAR.hoodRange[0] + pos * (Constants.NECTAR.hoodRange[1] - Constants.NECTAR.hoodRange[0]),
                        targetP, targetN, currentP, currentN, lastPowerP, lastPowerN,
                        shooterP.getCurrent(CurrentUnit.AMPS), shooterN.getCurrent(CurrentUnit.AMPS), shooterP.getCurrentPosition(), shooterN.getCurrentPosition(),
                        Constants.POLLEN.tune.kP, Constants.POLLEN.tune.kV, Constants.POLLEN.tune.kS, Constants.NECTAR.tune.kP, Constants.NECTAR.tune.kV, Constants.NECTAR.tune.kS,
                        pollenTS.getStatus(), nectarTS.getStatus(), aimP, aimN, pollenReady, nectarReady, pollenDip.active, nectarDip.active,
                        intake.getCurrent(CurrentUnit.AMPS), transfer.getCurrent(CurrentUnit.AMPS), intake.getVelocity(), transfer.getVelocity(), -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x));
                // save calibration point
                if (gamepad1.rightBumperWasPressed()) {
                    if (selected && Double.isFinite(distance) && velo > 0) {
                        double d = Math.round(distance * 2.0) / 2.0;
                        (pollen ? pollenPoints : nectarPoints).put(d, new double[]{velo, pos});
                        saved = String.format(Locale.US, "Velocity: lut.add(%.1f, %.1f);\nHood: lut.add(%.1f, %.3f);", d, velo, d, pos);
                        pointWriter.write(row(ms, pollen ? "POLLEN" : "NECTAR", distance, d, velo, pos, Math.toDegrees(robot.heading()), pollen ? aimP : aimN, index, pollen ? currentP : currentN, battery));
                        pointWriter.flush();
                        message = "Point saved";
                    } else message = "Select one shooter and check distance/velocity";
                }
                if (System.nanoTime() - lastFlush >= 500000000L) {
                    sampleWriter.flush();
                    eventWriter.flush();
                    lastFlush = System.nanoTime();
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
                telemetry.addData("saved points", pollenPoints.size() + nectarPoints.size());
                telemetry.addData("last saved", saved);
                telemetry.addData("Pollen LUT", getLUT(pollenPoints));
                telemetry.addData("Nectar LUT", getLUT(nectarPoints));
                telemetry.addData("Pollen dips", pollenDip.count);
                telemetry.addData("Nectar dips", nectarDip.count);
                telemetry.addData("Battery", battery);
                telemetry.addData("CSV", samples.getAbsolutePath());
                telemetry.addData("message", message);
                telemetry.update();
            }
        } catch (IOException e) {
            telemetry.addData("CSV error", e.getMessage());
            telemetry.update();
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
    public double updateShooter(double targetVel, double currentVel, DcMotorEx motor, Tune.ShooterCoefficients pid, double lastPower) {
        double power = 0;
        if (targetVel > 0 && Double.isFinite(currentVel)) {
            double error = targetVel - currentVel;
            power = pid.kV * targetVel + pid.kS + pid.kP * error;
            power = Double.isFinite(power) ? Math.max(0, Math.min(1, power)) : 0;
        }
        if (Math.abs(power - lastPower) >= 0.001 || (power == 0 && lastPower != 0)) {
            motor.setPower(power);
            return power;
        }
        return lastPower;
    }
    private double getVoltage() {
        double voltage = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (Double.isFinite(v) && v > 0) voltage = Math.min(voltage, v);
        }
        return Double.isFinite(voltage) ? voltage : Double.NaN;
    }
    private double getAngle(Pose target, Pose robot, double offsetX, double offsetY) {
        double h = robot.heading();
        double x = robot.x() + offsetX * Math.cos(h) - offsetY * Math.sin(h);
        double y = robot.y() + offsetX * Math.sin(h) + offsetY * Math.cos(h);
        double angle = Math.atan2(target.y() - y, target.x() - x) - h;
        return Math.toDegrees(Math.atan2(Math.sin(angle), Math.cos(angle)));
    }
    private String row(Object... values) {
        StringBuilder line = new StringBuilder();
        for (Object value : values) {
            if (line.length() > 0) line.append(',');
            line.append(value);
        }
        return line.append('\n').toString();
    }
    private class Dip {
        boolean active, armed;
        int count;
        double lastTarget = Double.NaN, start, min, inBand = -1;
        void update(double ms, String shooter, double target, double velocity, boolean ready, boolean feeding) throws IOException {
            if (target != lastTarget || target <= 0 || !Double.isFinite(velocity)) {
                if (active) eventWriter.write(row(ms, shooter, "CANCELLED", lastTarget, velocity, lastTarget - min, Double.NaN));
                active = armed = false;
                inBand = -1;
                lastTarget = target;
                return;
            }
            if (!active) {
                if (ready) armed = true;
                if (armed && feeding && target - velocity >= dipThreshold) {
                    active = true;
                    armed = false;
                    start = ms;
                    min = velocity;
                    inBand = -1;
                    count++;
                    eventWriter.write(row(ms, shooter, "DIP", target, velocity, target - velocity, Double.NaN));
                }
            } else {
                min = Math.min(min, velocity);
                if (Math.abs(target - velocity) <= tolerence) {
                    if (inBand < 0) inBand = ms;
                } else inBand = -1;
                boolean recovered = inBand >= 0 && ms - inBand >= settleMs;
                if (recovered || ms - start >= recoveryTimeout) {
                    eventWriter.write(row(ms, shooter, recovered ? "RECOVERED" : "TIMEOUT", target, velocity, target - min, recovered ? inBand - start : Double.NaN));
                    active = false;
                    armed = recovered;
                }
            }
        }
    }
    private long readySince(double target, double current, long since) {
        if (target <= 0 || !Double.isFinite(current) || Math.abs(target - current) > tolerence) return 0;
        return since == 0 ? System.nanoTime() : since;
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
