package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.lunala.Constants;
import org.firstinspires.ftc.teamcode.enums.enums;

public class ShooterSS {
    private Follower follower;
    private final DcMotorEx motor;
    private final Servo hood;
    private final PIDFCoefficients pid;
    private enums.shooter status;
    private InterpLUT veloLUT, hoodLUT;
    private double distance = Double.NaN;
    private final double offsetX;
    private final double offsetY;
    private double offset;
    private long failTime = 0;
    private boolean motorError = false, encoderError = false, aligning = false;
    private double idle = 0, targetVelocity = 0, targetHood = 0;

    private static final double VELOCITY_TOLERANCE = 60;
    private static final double MIN_FEEDBACK_VELOCITY = 10;
    private static final double MIN_MONITORED_TARGET = 200;
    private static final long FAILURE_TIMEOUT = 500;

    public ShooterSS(Follower follower, DcMotorEx motor, PIDFCoefficients pid, Servo hood, double offsetX, double offsetY, double offset) {
        this.follower = follower;
        this.motor = motor;
        this.hood = hood;
        this.pid = pid;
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
        motor.setVelocityPIDFCoefficients(pid.p, pid.i, pid.d, pid.f);
        motor.setVelocity(0);
        status = enums.shooter.ZERO;
    }
    public void updateShooter(double targetVel){
        double currentVel = motor.getVelocity();
        if(targetVel<=0) motor.setPower(0);
        else if(currentVel<targetVel) motor.setPower(1);
        else motor.setPower(0);
    }
    public void update(Follower follower) {
        this.follower = follower;
        if (status == enums.shooter.ERROR) return;
        // target velocity
        if (!aligning) targetVelocity = idle;
        // motor check
        if (isMotorDead()) {
            emergencyStop();
            return;
        }
        // updateShooter(targetVelocity);
        motor.setVelocity(targetVelocity);
        double current = motor.getVelocity();
        double error = Math.abs(targetVelocity - current);
        // status
        if (targetVelocity == 0) {
            if (Math.abs(current) < VELOCITY_TOLERANCE)
                status = enums.shooter.ZERO;
            else
                status = motor.getZeroPowerBehavior() == DcMotor.ZeroPowerBehavior.BRAKE ? enums.shooter.BREAK : enums.shooter.FLOATING;
        } else if (aligning) {
            status = error < VELOCITY_TOLERANCE ? enums.shooter.READY : enums.shooter.REVVING;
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
        status = Math.abs(error) < VELOCITY_TOLERANCE ? enums.shooter.READY : enums.shooter.REVVING;
    }
    public void stopAligning() {
        aligning = false;
        targetVelocity = idle;
        failTime = 0;
    }
    private boolean isMotorDead() {
        double current = motor.getCurrent(CurrentUnit.AMPS);
        double velocity = motor.getVelocity();
        boolean stopped = Math.abs(velocity) < MIN_FEEDBACK_VELOCITY && Math.abs(targetVelocity) > MIN_MONITORED_TARGET;
        if (stopped) {
            if (failTime == 0) failTime = System.currentTimeMillis();
            if (System.currentTimeMillis() - failTime >= FAILURE_TIMEOUT) {
                motorError = current < 0.1;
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
        motor.setVelocity(0);
        motor.setPower(0);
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
        return status == enums.shooter.READY;
    }
    public double getTargetVelocity() {
        return targetVelocity;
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
                        "-- PIDF --\n" +
                        "P: %.4f\n" +
                        "I: %.4f\n" +
                        "D: %.4f\n" +
                        "F: %.4f\n",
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
                pid.p,
                pid.i,
                pid.d,
                pid.f
        );
    }
}