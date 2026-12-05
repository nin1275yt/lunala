package org.firstinspires.ftc.teamcode.testCode.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.lunala.Constants;
import org.firstinspires.ftc.teamcode.subsystems.TurretSS;
import org.firstinspires.ftc.teamcode.utils.Caching;
import org.firstinspires.ftc.teamcode.utils.Combined;

@Configurable
@TeleOp(name = "turret tracking", group = "test_35707")
public class turretTracking extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Follower follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        follower.setPose(Constants.POSES.startPoses[2]);
        Combined.CombinedServo turretP = new Combined.CombinedServo(new Caching.CachingServo(hardwareMap.get(Servo.class, "turretP1")), new Caching.CachingServo(hardwareMap.get(Servo.class, "turretP2"))); // 2x axon mini
        Combined.CombinedServo turretN = new Combined.CombinedServo(new Caching.CachingServo(hardwareMap.get(Servo.class, "turretN1")), new Caching.CachingServo(hardwareMap.get(Servo.class, "turretN2"))); // 2x axon mini
        TurretSS pollenTS = new TurretSS(follower, turretP, hardwareMap.get(DcMotor.class, "leftRear"), -4.58, 0, 0);
        TurretSS nectarTS = new TurretSS(follower, turretN, hardwareMap.get(DcMotor.class, "rightRear"), 3.53, 0, 0);
        waitForStart();
        if (isStopRequested()) return;
        while (opModeIsActive()) {
            nectarTS.update(follower);
            pollenTS.update(follower);
            ManualDrive.driveOrHold(
                    follower,
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x
            );
            follower.update();
            pollenTS.align(Constants.POSES.targets[2]);
            nectarTS.align(Constants.POSES.targets[2]);
            telemetry.addLine(nectarTS.telemetry());
            telemetry.addLine(pollenTS.telemetry());
            telemetry.update();
        }
    }
}