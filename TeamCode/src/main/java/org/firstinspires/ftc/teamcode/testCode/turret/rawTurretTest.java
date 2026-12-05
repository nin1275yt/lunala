package org.firstinspires.ftc.teamcode.testCode.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.lunala.Constants;
import org.firstinspires.ftc.teamcode.utils.Caching;
import org.firstinspires.ftc.teamcode.utils.Combined;

@Configurable
@TeleOp(name = "raw turret test", group = "test_35707")
public class rawTurretTest extends LinearOpMode {
    private static final double GEAR_RATIO =
            (100.0 / 24.0) * // first stage
                    (20.0 / 83.0); // second stage
    public static double angle = 0;
    Combined.CombinedServo turretP;
    Combined.CombinedServo turretN;

    @Override
    public void runOpMode() throws InterruptedException {
        turretP = new Combined.CombinedServo(new Caching.CachingServo(hardwareMap.get(Servo.class, "turretP1")), new Caching.CachingServo(hardwareMap.get(Servo.class, "turretP2"))); // 2x axon mini
        turretN = new Combined.CombinedServo(new Caching.CachingServo(hardwareMap.get(Servo.class, "turretN1")), new Caching.CachingServo(hardwareMap.get(Servo.class, "turretN2"))); // 2x axon mini
        waitForStart();
        if (isStopRequested()) return;
        while (opModeIsActive()) {
            setPos(angle);
            telemetry.addData("angle", angle);
            telemetry.addData("turretP", turretP.getPosition());
            telemetry.addData("turretN", turretN.getPosition());
            telemetry.update();
        }
    }
    private void setPos(double angle) {
        double position = 0.5 + angle / (GEAR_RATIO * 360.0);
        position = Math.max(0.0, Math.min(1.0, position));
        turretP.setPosition(position);
        turretN.setPosition(position);
    }
}