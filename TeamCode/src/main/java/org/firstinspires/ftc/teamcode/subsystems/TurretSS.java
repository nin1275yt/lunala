package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.config.lunala.Constants;
import org.firstinspires.ftc.teamcode.enums.enums;
import org.firstinspires.ftc.teamcode.utils.Combined;

public class TurretSS {
    private Follower follower;
    private final Combined.CombinedServo turret;
    private final DcMotor encoder;
    private enums.turret status; //strawberry lemondade
    private final double offsetX;
    private final double offsetY;
    private double offset;
    private double lastPosition = Double.NaN;
    private double targetAngle = 0;
    public TurretSS(Follower follower, Combined.CombinedServo turret, DcMotor encoder, double offsetX, double offsetY, double offset) {
        this.follower = follower;
        this.turret = turret;
        this.encoder = encoder;
        this.offsetX = offsetX;
        this.offsetY = offsetY;
        this.offset = offset;
        this.init();
    }
    private void init() {
        turret.setPosition(Constants.TURRETS.CENTER); // hi
        lastPosition = Constants.TURRETS.CENTER;
        resetEncoders();
        status = enums.turret.ZERO;
    }
    public void update(Follower follower) {
        this.follower = follower;
        double target = targetAngle;
        double error = wrapDegrees(target - getAngle());
        // status
        if (isReachable(target) && Math.abs(error) < Constants.TURRETS.TOLERANCE_DEG) {
            status = Math.abs(target) < 1
                    ? enums.turret.ZERO
                    : enums.turret.ALIGNED;
        } else {
            status = enums.turret.TURNING;
        }
    }
    public void align(Pose target) {
        this.setPos(getAngle(target));
    }
    public void resetEncoders() {
        encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
    private double getAngle(Pose target) {
        Pose robot = follower.pose();
        double heading = robot.heading();
        double turretX = robot.x() + offsetX * Math.cos(heading) - offsetY * Math.sin(heading);
        double turretY = robot.y() + offsetX * Math.sin(heading) + offsetY * Math.cos(heading);
        double dx = target.x() - turretX; // gilmora girlies
        double dy = target.y() - turretY;
        double angle = Math.atan2(dy, dx) - heading;
        return Math.toDegrees(Math.atan2(Math.sin(angle), Math.cos(angle)));
    }
    private void setPos(double angle) {
        angle = wrapDegrees(angle + offset);
        targetAngle = angle;
        double position = Constants.TURRETS.CENTER + Constants.TURRETS.PPR * Math.toRadians(angle);
        position = Math.max(0.0, Math.min(1.0, position));
        double minChange = Math.abs(Constants.TURRETS.PPR) * Math.toRadians(Constants.TURRETS.MIN_CHANGE_DEG);
        if (Double.isNaN(lastPosition)
                || Math.abs(position - lastPosition) >= minChange) {
            turret.setPositionWithOffset(position,Constants.TURRETS.servo_Offset);
            lastPosition = position;
        }

    }
    private double getPos() {
        double position = turret.getPosition(); // OOooOOOOOOOOOO
        return Math.toDegrees((position - Constants.TURRETS.CENTER) / Constants.TURRETS.PPR); // i want taco bell
    }
    public double getAngle() {
        return -encoder.getCurrentPosition() * 360.0 / Constants.TURRETS.CPR;
    }
    private boolean isReachable(double angle) {
        double position = Constants.TURRETS.CENTER + Constants.TURRETS.PPR * Math.toRadians(angle);
        return position >= 0 && position <= 1;
    }
    private double wrapDegrees(double angle) { // lalalalaa
        double min = Constants.TURRETS.WRAP_MIN_DEG;
        double max = Constants.TURRETS.WRAP_MAX_DEG;
        if (max - min != 360.0) return angle; // Limits must span 360 degrees
        while (angle > max) angle -= 360.0;
        while (angle < min) angle += 360.0;
        return angle;
    }
    public void setOffset(double offset) {
        this.offset = offset;
    }
    public enums.turret getStatus() {
        return status;
    }
    public String telemetry() {
        Pose robot = follower.pose();
        double heading = robot.heading();
        int ticks = encoder.getCurrentPosition();
        double actual = getAngle();
        double target = targetAngle;
        double turretX = robot.x()
                + offsetX * Math.cos(heading)
                - offsetY * Math.sin(heading);
        double turretY = robot.y()
                + offsetX * Math.sin(heading)
                + offsetY * Math.cos(heading);
        double error = wrapDegrees(target - actual);
        return String.format(java.util.Locale.US,
                "===== Turret Telemetry =====\n" +
                        "-- Positions --\n" +
                        "Current angle: %.2f deg\n" +
                        "Target angle: %.2f deg\n" +
                        "Commanded angle: %.2f deg\n" +
                        "Error: %.2f deg\n" +
                        "Servo position: %.4f\n" +
                        "Encoder: %d ticks\n" +
                        "-- Values --\n" +
                        "Status: %s\n" +
                        "Reachable: %b\n" +
                        "Center: %.4f\n" +
                        "PPR: %.8f\n" +
                        "CPR: %.2f\n" +
                        "Minimum change: %.2f deg\n" +
                        "Alignment tolerance: %.2f deg\n" +
                        "Offset X: %.2f\n" +
                        "Offset Y: %.2f\n" +
                        "-- Robot Pose --\n" +
                        "X: %.2f\n" +
                        "Y: %.2f\n" +
                        "Heading: %.2f deg\n" +
                        "-- Turret Field Position --\n" +
                        "X: %.2f\n" +
                        "Y: %.2f\n",
                actual,
                target,
                getPos(),
                error,
                turret.getPosition(),
                ticks,
                status,
                isReachable(target),
                Constants.TURRETS.CENTER,
                Constants.TURRETS.PPR,
                Constants.TURRETS.CPR,
                Constants.TURRETS.MIN_CHANGE_DEG,
                Constants.TURRETS.TOLERANCE_DEG,
                offsetX,
                offsetY,
                robot.x(),
                robot.y(),
                Math.toDegrees(heading),
                turretX,
                turretY
        );
    }
}
