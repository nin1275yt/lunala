package org.firstinspires.ftc.teamcode.testCode.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.Combined;

@Configurable
@TeleOp(name = "resetTurrets", group = "test_35707")
public class resetTurrets extends LinearOpMode {
    public static double pos = 0.5;
    @Override
    public void runOpMode() {
        Combined.CombinedServo turrets = new Combined.CombinedServo(hardwareMap.get(Servo.class, "turretP1"), hardwareMap.get(Servo.class, "turretP2"), hardwareMap.get(Servo.class, "turretN1"), hardwareMap.get(Servo.class, "turretN2"));
        waitForStart();
        if (isStopRequested()) return;
        while (opModeIsActive()) {
            turrets.setPosition(pos);
        }
    }
}
