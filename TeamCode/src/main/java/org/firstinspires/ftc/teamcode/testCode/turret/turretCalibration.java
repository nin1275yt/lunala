package org.firstinspires.ftc.teamcode.testCode.turret;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.Combined;
import org.firstinspires.ftc.teamcode.utils.MultipleTelemetry;

@Configurable
@TeleOp(name = "Turret Calibration", group = "test_35707")
public class turretCalibration extends LinearOpMode {
    public static boolean pollen = true;
    public static double position = 0.5;
    public static double measuredAngle = 90;
    public static boolean reset = false;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        Combined.CombinedServo turret = new Combined.CombinedServo(
                hardwareMap.get(Servo.class, pollen ? "turretP1" : "turretN1"),
                hardwareMap.get(Servo.class, pollen ? "turretP2" : "turretN2"));
        DcMotor encoder = hardwareMap.get(DcMotor.class, pollen ? "leftRear" : "rightRear");

        double center = 0.5;
        int zero = 0;
        boolean centered = false;
        boolean lastA = false;

        turret.setPosition(0.5);
        waitForStart();

        while (opModeIsActive()) {
            double pos = Math.max(0, Math.min(1, position));
            turret.setPosition(pos);

            // save center
            if ((gamepad1.a && !lastA) || reset) {
                center = pos;
                zero = encoder.getCurrentPosition();
                centered = true;
                reset = false;
            }
            lastA = gamepad1.a;

            int ticks = encoder.getCurrentPosition() - zero;
            double ppr = (pos - center) / Math.toRadians(measuredAngle);
            double cpr = Math.abs(ticks * 360.0 / measuredAngle);

            // telemetry
            telemetry.addData("Turret", pollen ? "Pollen" : "Nectar");
            telemetry.addData("Position", pos);
            telemetry.addData("Center", center);
            telemetry.addData("Encoder", ticks);
            telemetry.addData("Measured Angle", measuredAngle);
            telemetry.addData("Centered", centered);

            if (centered && measuredAngle != 0 && ppr != 0) {
                telemetry.addData("PPR", "%.8f", ppr);
                telemetry.addData("CPR", "%.2f", cpr);
                telemetry.addData("Turret Range", "%.2f", 360 / (2 * Math.PI * Math.abs(ppr)));
            }
            telemetry.update();
        }
    }
}
