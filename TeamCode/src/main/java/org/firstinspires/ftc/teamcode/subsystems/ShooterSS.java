package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.lunala.Constants;
import org.firstinspires.ftc.teamcode.enums.enums;
import org.firstinspires.ftc.teamcode.utils.Tune;

@Configurable
public class ShooterSS {
    private Follower follower;
    private final DcMotorEx motor;
    private final Servo hood;
    private enums.shooter status;
    private InterpLUT veloLUT, hoodLUT;
    private double distance = Double.NaN;
    private double currentVelocity;
    private final double offsetX;
    private final double offsetY;
    private double offset;
    private long failTime = 0;
    private boolean motorError = false, encoderError = false, aligning = false;
    private double idle = 0, targetVelocity = 0, targetHood = 0;
    private final Tune.ShooterCoefficients pid;
    public static double POWER_WRITE_STEP = 0.001;
    private double lastPower = 0;
    private double feedforward = 0;
    private double feedback = 0;
    private static final double VELOCITY_TOLERANCE = 60;
    private static final double MIN_FEEDBACK_VELOCITY = 10;
    private static final double MIN_MONITORED_TARGET = 200;
    private static final long FAILURE_TIMEOUT = 500;

    public ShooterSS(Follower follower, DcMotorEx motor, Tune.ShooterCoefficients pid, Servo hood, double offsetX, double offsetY, double offset) {
        this.follower = follower;
        this.motor = motor;
        this.pid = pid;
        this.hood = hood;
        this.offsetX = offsetX;
        this.offsetY = offsetY;
        this.offset = offset;
        init();
    }
    private void init() {
        status = enums.shooter.FLOATING;
        hood.setPosition(0);
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        lastPower = 0;
        status = enums.shooter.ZERO;
    }
    public void updateShooter(double targetVel) {
        if (status == enums.shooter.ERROR) return;
        updateShooter(targetVel, motor.getVelocity());
    }
    private void updateShooter(double targetVel, double currentVel) {
        if (!Double.isFinite(currentVel) || !Double.isFinite(targetVel)) {
            encoderError = !Double.isFinite(currentVel);
            emergencyStop();
            return;
        }
        if (targetVel == 0) {
            feedforward = feedback = 0;
            setPower(0);
            return;
        }
        double error = targetVel - currentVel;
        feedforward = pid.kV * targetVel + pid.kS * Math.signum(targetVel);
        feedback = pid.kP * error;
        double power = feedforward + feedback;
        if (!Double.isFinite(power)) {
            emergencyStop();
            return;
        }
        if (targetVel > 0) power = Math.max(0, Math.min(1, power));
        else power = Math.max(-1, Math.min(0, power));
        setPower(power);
    }
    private void setPower(double power) {
        if (Math.abs(power - lastPower) >= POWER_WRITE_STEP
                || (power == 0 && lastPower != 0)
                || Math.signum(power) != Math.signum(lastPower)) {
            motor.setPower(power);
            lastPower = power;
        }
    }
    public void update(Follower follower) {
        this.follower = follower;
        if (status == enums.shooter.ERROR) return;
        // target velocity
        if (!aligning) targetVelocity = idle;
        currentVelocity = motor.getVelocity();
        // motor check
        if (isMotorDead(currentVelocity)) {
            emergencyStop();
            return;
        }
        // update shooter controller
        updateShooter(targetVelocity, currentVelocity);
        if (status == enums.shooter.ERROR) return;
        double error = Math.abs(targetVelocity - currentVelocity);
        // status
        if (targetVelocity == 0) {
            if (Math.abs(currentVelocity) < VELOCITY_TOLERANCE)
                status = enums.shooter.ZERO;
            else
                status = motor.getZeroPowerBehavior() == DcMotor.ZeroPowerBehavior.BRAKE
                        ? enums.shooter.BREAK
                        : enums.shooter.FLOATING;
        } else if (aligning) {
            status = targetVelocity > 0 && error < VELOCITY_TOLERANCE
                    ? enums.shooter.READY
                    : enums.shooter.REVVING;
        } else {
            status = enums.shooter.IDLE;
        }
    }
    public void setLUT(InterpLUT veloLUT, InterpLUT hoodLUT) {
        this.veloLUT = veloLUT;
        this.hoodLUT = hoodLUT;
    }
    public void align(Pose target) {
        if (status == enums.shooter.ERROR || veloLUT == null || hoodLUT == null) return;
        aligning = true;
        distance = getDistance(target);
        targetVelocity = calculateVelo(distance);
        // compensation calc
        double current = motor.getVelocity();
        double error = targetVelocity - current;
        double compensation = error * Constants.SHOOTERS.hoodK;
        // hood calc
        targetHood = calculateHood(distance) + compensation;
        targetHood = Math.max(0.0, Math.min(1.0, targetHood));
        hood.setPosition(targetHood);
        // status
        status = targetVelocity > 0 && Math.abs(error) < VELOCITY_TOLERANCE
                ? enums.shooter.READY
                : enums.shooter.REVVING;
    }
    public void stopAligning() {
        aligning = false;
        targetVelocity = idle;
        failTime = 0;
        if (status != enums.shooter.ERROR) status = idle == 0 ? enums.shooter.FLOATING : enums.shooter.IDLE;
    }
    private boolean isMotorDead(double velocity) {
        boolean stopped = Math.abs(velocity) < MIN_FEEDBACK_VELOCITY && Math.abs(targetVelocity) > MIN_MONITORED_TARGET;
        if (stopped) {
            if (failTime == 0) failTime = System.currentTimeMillis();
            if (System.currentTimeMillis() - failTime >= FAILURE_TIMEOUT) {
                motorError = motor.getCurrent(CurrentUnit.AMPS) < 0.1;
                encoderError = !motorError;
            }
        } else {
            failTime = 0;
            motorError = encoderError = false;
        }
        return motorError || encoderError;
    }
    private void emergencyStop() {
        aligning = false;
        targetVelocity = targetHood = 0;
        feedforward = feedback = 0;
        motor.setPower(0);
        lastPower = 0;
        motor.setMotorDisable();
        hood.setPosition(0);
        status = enums.shooter.ERROR;
    }
    private double calculateHood(double distance) {
        return hoodLUT.get(distance);
    }
    private double calculateVelo(double distance) {
        return veloLUT.get(distance);
    }
    private double getDistance(Pose target) {
        Pose robot = follower.pose();
        double heading = robot.heading();
        double x = robot.x() + offsetX * Math.cos(heading) - offsetY * Math.sin(heading);
        double y = robot.y() + offsetX * Math.sin(heading) + offsetY * Math.cos(heading);
        return Math.hypot(target.x() - x, target.y() - y) + offset;
    }
    public void setIdle(double idle) {
        this.idle = idle;
    }
    public void setOffset(double offset) {
        this.offset = offset;
    }
    public enums.shooter getStatus() {
        return status;
    }
    public boolean isAligning() {
        return aligning;
    }
    public boolean isReady() {
        return status == enums.shooter.READY && aligning && targetVelocity > 0;
    }
    public double getTargetVelocity() {
        return targetVelocity;
    }
    public double getCurrentVelocity() {
        return currentVelocity;
    }
    public double getTargetHood() {
        return targetHood;
    }
    public double getDistance() {
        return distance;
    }
    public String telemetry() {
        double currentVelocity = motor.getVelocity();
        double currentAmps = motor.getCurrent(CurrentUnit.AMPS);
        double lutHood = Double.NaN;
        if (hoodLUT != null && Double.isFinite(distance))
            lutHood = calculateHood(distance);
        long failureDuration = failTime == 0 ? 0 : System.currentTimeMillis() - failTime;

        return String.format(java.util.Locale.US,
                "===== Shooter Telemetry =====\n" +
                        "-- Status --\n" +
                        "Status: %s\n" +
                        "Aligning: %s\n" +
                        "Motor enabled: %s\n" +
                        "Motor error: %s\n" +
                        "Encoder error: %s\n" +
                        "Failure timer: %d ms\n" +
                        "-- Flywheel --\n" +
                        "Encoder position: %d ticks\n" +
                        "Current velocity: %.1f ticks/sec\n" +
                        "Target velocity: %.1f ticks/sec\n" +
                        "Velocity error: %.1f ticks/sec\n" +
                        "Idle velocity: %.1f ticks/sec\n" +
                        "Motor power: %.3f\n" +
                        "Motor current: %.2f A\n" +
                        "-- Hood --\n" +
                        "Current servo position: %.4f\n" +
                        "Target hood position: %.4f\n" +
                        "LUT hood position: %.4f\n" +
                        "-- Shot --\n" +
                        "Distance: %.2f\n" +
                        "-- Controller --\n" +
                        "kP: %.8f\n" +
                        "kV: %.8f\n" +
                        "kS: %.4f\n" +
                        "Feedforward: %.4f\n" +
                        "Feedback: %.4f\n",
                status,
                aligning,
                motor.isMotorEnabled(),
                motorError,
                encoderError,
                failureDuration,
                motor.getCurrentPosition(),
                currentVelocity,
                targetVelocity,
                targetVelocity - currentVelocity,
                idle,
                motor.getPower(),
                currentAmps,
                hood.getPosition(),
                targetHood,
                lutHood,
                distance,
                pid.kP,
                pid.kV,
                pid.kS,
                feedforward,
                feedback
        );
    }
}
