package org.firstinspires.ftc.teamcode.testCode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
@TeleOp(name = "servoTester", group = "test_35707")
public class servoTester extends LinearOpMode {
    public static double pos = 0;
    public static String name = "hoodN";
    public static Double[] limits = {0.0, 1.0};
    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, name);
        servo.scaleRange(limits[0], limits[1]);
        waitForStart();
        if (isStopRequested()) return;
        while (opModeIsActive()) {
            servo.setPosition(pos);
        }
    }
}
