package org.firstinspires.ftc.teamcode.testCode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.lunala.Constants;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSS;
import org.firstinspires.ftc.teamcode.subsystems.TurretSS;
import org.firstinspires.ftc.teamcode.utils.Caching;
import org.firstinspires.ftc.teamcode.utils.Combined;

@Configurable
@TeleOp(name = "measure distance", group = "test_35707")
public class measureDistance extends LinearOpMode {
    public static double velo = 900;
    public static double pos = 0;
    public static boolean shoot = false;
    public static boolean pollen = true;
    public static boolean nectar = false;
    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        follower.setPose(Constants.POSES.startPoses[1]);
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
        hoodP.scaleRange(Constants.POLLEN.hoodRange[0], Constants.POLLEN.hoodRange[1]);
        hoodN.scaleRange(Constants.NECTAR.hoodRange[0], Constants.NECTAR.hoodRange[1]);
        hoodP.setPosition(0);
        hoodN.setPosition(0);
        waitForStart();
        if (isStopRequested()) return;
        while (opModeIsActive()) {
            nectarTS.update(follower);
            pollenTS.update(follower);
            follower.manual(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x
            );
            follower.update();
            pollenTS.align(Constants.POSES.targets[1]);
            nectarTS.align(Constants.POSES.targets[1]);
            if (gamepad1.left_trigger_pressed) {
                intake.setPower(1);
                transfer.setPower(1);
            } else if (gamepad1.right_trigger_pressed) {
                intake.setPower(-1);
                transfer.setPower(-1);
            } else {
                intake.setPower(0);
                transfer.setPower(0);
            }
            if (shoot) {
                updateShooter(pollen ? velo : 0, shooterP);
                updateShooter(nectar ? velo : 0, shooterN);
            } else {
                updateShooter(0, shooterP);
                updateShooter(0, shooterN);
            }
            if (gamepad1.aWasPressed()) shoot = !shoot;
            hoodP.setPosition(pos);
            hoodN.setPosition(pos);
            telemetry.addData("pollen distance", getDistance(Constants.POSES.targets[1], follower, -4.58, 0) + " inches");
            telemetry.addData("nectar distance", getDistance(Constants.POSES.targets[1], follower, 3.53, 0) + " inches");
            telemetry.addData("pollen velo", shooterP.getVelocity());
            telemetry.addData("nectar velo", shooterN.getVelocity());
            telemetry.update();
        }
    }
    private double getDistance(Pose target, Follower follower, double offsetX, double offsetY) {
        Pose robot = follower.pose();
        double heading = robot.heading();
        double x = robot.x() + offsetX * Math.cos(heading) - offsetY * Math.sin(heading);
        double y = robot.y() + offsetX * Math.sin(heading) + offsetY * Math.cos(heading);
        return Math.hypot(target.x() - x, target.y() - y);
    }
    public void updateShooter(double targetVel, DcMotorEx motor){
        double currentVel = motor.getVelocity();
        if(targetVel<=0) motor.setPower(0);
        else if(currentVel<targetVel) motor.setPower(1);
        else motor.setPower(0);
    }
}