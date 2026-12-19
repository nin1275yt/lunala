package org.firstinspires.ftc.teamcode.teleop.lunala;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;
import com.skeletonarmy.marrow.zones.PolygonZone;

import org.firstinspires.ftc.teamcode.config.lunala.Constants;
import org.firstinspires.ftc.teamcode.enums.enums;
import org.firstinspires.ftc.teamcode.subsystems.LEDSS;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSS;
import org.firstinspires.ftc.teamcode.subsystems.TurretSS;
import org.firstinspires.ftc.teamcode.utils.Caching;
import org.firstinspires.ftc.teamcode.utils.Combined.CombinedServo;
import org.firstinspires.ftc.teamcode.utils.MultipleTelemetry;
import org.firstinspires.ftc.teamcode.utils.PanelsRobot;
import org.firstinspires.ftc.teamcode.utils.TelemetryM;

import java.util.LinkedHashMap;
import java.util.Map;

@Configurable
@TeleOp(name = "Main V1", group = ".ftc35707")
public class MainV1 extends OpMode {
    private Caching.CachingDcMotorEx intake, transfer;
    private Caching.CachingServo stopper, flower;
    private Follower follower;
    private final PanelsRobot panelsRobot = new PanelsRobot();
    private DigitalChannel bb, cL, cR;
    TelemetryM telemetryM;
    private final Prompter prompter = new Prompter(this);
    // subsystems
    LEDSS ledss;
    LEDSS debugR;
    LEDSS debugL;
    ShooterSS pollenSS;
    ShooterSS nectarSS;
    TurretSS pollenTS;
    TurretSS nectarTS;
    // vars
    private Pose target;  // code codeocoocc di0d-f
    private enums.ALLIANCE alliance;
    private enums.STARTING_POS startPos;
    private enums.DEBUG_LED_STATUS debug_led_status;
    private final PolygonZone robotZone = new PolygonZone(18, 18);
    private final Timer loop = new Timer();
    private final Timer flash = new Timer();
    private final Timer telemetryTimer = new Timer();
    private final Timer profiler = new Timer();
    private final Map<LynxModule, LynxModule.BulkCachingMode> hubs = new LinkedHashMap<>();
    public static double feedMaxDip = 100; // ticks/sec below target once feeding
    private boolean feeding;
    private boolean lastReady;
    private boolean debug = false;
    private boolean christmas = false;

    @Override
    public void init() {
        panelsRobot.init();
        if (Constants.AUTO.lastPose == null) prompter.prompt("alliance", new OptionPrompt<>("Select Alliance", enums.ALLIANCE.RED, enums.ALLIANCE.BLUE))
                .prompt("start_pos", new OptionPrompt<>("Starting Position", enums.STARTING_POS.TOP, enums.STARTING_POS.BOTTOM))
                .onComplete(this::onPromptsComplete);
        christmas = false;
        // motors
        Caching.CachingDcMotorEx shooterP = new Caching.CachingDcMotorEx(hardwareMap.get(DcMotorEx.class, "shooterP")); // 6000 rpm
        Caching.CachingDcMotorEx shooterN = new Caching.CachingDcMotorEx(hardwareMap.get(DcMotorEx.class, "shooterN")); // 6000 rpm
        intake = new Caching.CachingDcMotorEx(hardwareMap.get(DcMotorEx.class, "intake")); // 2200 rpm
        transfer = new Caching.CachingDcMotorEx(hardwareMap.get(DcMotorEx.class, "transfer")); // 2000 rpm
        // servos
        Caching.CachingServo hoodP = new Caching.CachingServo(hardwareMap.get(Servo.class, "hoodP")); // 1x swyft speed
        Caching.CachingServo hoodN = new Caching.CachingServo(hardwareMap.get(Servo.class, "hoodN")); // 1x swyft speed
        stopper = new Caching.CachingServo(hardwareMap.get(Servo.class, "stopper")); // 1x swyft speed
        flower = new Caching.CachingServo(hardwareMap.get(Servo.class, "flower")); // 1x axon max
        Caching.CachingServo leds = new Caching.CachingServo(hardwareMap.get(Servo.class, "leds")); // 2x gobilda leds
        CombinedServo turretP = new CombinedServo(new Caching.CachingServo(hardwareMap.get(Servo.class, "turretP1")), new Caching.CachingServo(hardwareMap.get(Servo.class, "turretP2"))); // 2x axon mini
        CombinedServo turretN = new CombinedServo(new Caching.CachingServo(hardwareMap.get(Servo.class, "turretN1")), new Caching.CachingServo(hardwareMap.get(Servo.class, "turretN2"))); // 2x axon mini
        // sensors
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        bb = hardwareMap.get(DigitalChannel.class, "bb");
        cL = hardwareMap.get(DigitalChannel.class, "cL");
        cR = hardwareMap.get(DigitalChannel.class, "cR");
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        MultipleTelemetry telemetry = new MultipleTelemetry(this.telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        telemetryM = new TelemetryM(telemetry, debug);
        // reverse
        shooterP.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        // reset mode
        transfer.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        transfer.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        bb.setMode(DigitalChannel.Mode.INPUT);
        // pinpoint.recalibrateIMU();
        // limits
        hoodP.scaleRange(Constants.POLLEN.hoodRange[0], Constants.POLLEN.hoodRange[1]);
        hoodN.scaleRange(Constants.NECTAR.hoodRange[0], Constants.NECTAR.hoodRange[1]);
        flower.scaleRange(Constants.FLOWER.range[0], Constants.FLOWER.range[1]);
        stopper.scaleRange(Constants.STOPPER.range[0], Constants.STOPPER.range[1]);
        // subsystems
        ledss = new LEDSS(leds);
        debugL = new LEDSS(hardwareMap.get(DigitalChannel.class, "redL"), hardwareMap.get(DigitalChannel.class, "greenL"));
        debugR = new LEDSS(hardwareMap.get(DigitalChannel.class, "redR"), hardwareMap.get(DigitalChannel.class, "greenR"));
        pollenSS = new ShooterSS(follower, shooterP, Constants.POLLEN.tune, hoodP, -4.58, 0, Constants.POLLEN.shooter_offset);
        nectarSS = new ShooterSS(follower, shooterN, Constants.NECTAR.tune, hoodN, 3.53, 0, Constants.NECTAR.shooter_offset);
        pollenTS = new TurretSS(follower, turretP, hardwareMap.get(DcMotor.class, "leftRear"), -4.58, 0, Constants.POLLEN.turret_offset);
        nectarTS = new TurretSS(follower, turretN, hardwareMap.get(DcMotor.class, "rightRear"), 3.53, 0, Constants.NECTAR.turret_offset);
        // init
        pollenSS.setIdle(Constants.POLLEN.idle);
        nectarSS.setIdle(Constants.TELEOP.pollenOnly ? 0 : Constants.NECTAR.idle);
        flower.setPosition(Constants.FLOWER.INIT);
        ledss.setColor(Constants.LED.INIT);
        debugR.setColor(enums.DEBUG_LED.AMBER);
        debugL.setColor(enums.DEBUG_LED.AMBER);
        pollenSS.setLUT(Constants.POLLEN.shooterLUT(), Constants.POLLEN.hoodLUT());
        nectarSS.setLUT(Constants.NECTAR.shooterLUT(), Constants.NECTAR.hoodLUT());
        stopper.setPosition(Constants.STOPPER.CLOSE);
        if (Constants.AUTO.lastPose != null) {
            follower.setPose(Constants.AUTO.lastPose);
            alliance = Constants.AUTO.alliance;
            Constants.AUTO.lastPose = null;
            Constants.AUTO.alliance = null;
            telemetryM.addLine("LUNALA Team 35707");
            telemetryM.addLine(true, "INIT DONE!");
            telemetryM.addData(true, "Alliance", alliance);
            telemetryM.addData(true, "Starting pos", follower.pose());
            telemetryM.update();
        }
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hubs.put(hub, hub.getBulkCachingMode());
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }
    public void onPromptsComplete() {
        alliance = prompter.get("alliance");
        startPos = prompter.get("start_pos");
        if (startPos == enums.STARTING_POS.TOP) {
            if (alliance == enums.ALLIANCE.RED) follower.setPose(Constants.POSES.startPoses[0]);
            if (alliance == enums.ALLIANCE.BLUE) follower.setPose(Constants.POSES.startPoses[1]);
        }
        if (startPos == enums.STARTING_POS.BOTTOM) {
            if (alliance == enums.ALLIANCE.RED) follower.setPose(Constants.POSES.startPoses[2]);
            if (alliance == enums.ALLIANCE.BLUE) follower.setPose(Constants.POSES.startPoses[3]);
        }
        christmas = true;
        telemetryM.addLine("LUNALA Team 35707");
        telemetryM.addLine(true, "------DEBUG------");
        telemetryM.addLine(true, "INIT DONE!");
        telemetryM.addData(true, "Alliance", alliance);
        telemetryM.addData(true, "Starting pos", startPos);
        telemetryM.addLine(true, "------DEBUG------");
        telemetryM.update();
    }

    @Override
    public void init_loop() {
        for (LynxModule hub : hubs.keySet()) hub.clearBulkCache();
        prompter.run();
        if (gamepad1.optionsWasPressed()) telemetryM.setDebug(debug = !debug);
        if (christmas) {
            if (flash.milliseconds() > 600) {
                flash.reset();
            } else if (flash.milliseconds() > 300) {
                debugR.setColor(enums.DEBUG_LED.RED);
                debugL.setColor(enums.DEBUG_LED.GREEN);
            } else {
                debugR.setColor(enums.DEBUG_LED.GREEN);
                debugL.setColor(enums.DEBUG_LED.RED);
            }
        }
    }

    @Override
    public void start() {
        flower.setPosition(Constants.FLOWER.IDLE);
        debugR.setColor(enums.DEBUG_LED.RED);
        debugL.setColor(enums.DEBUG_LED.GREEN);
        pollenTS.resetEncoders();
        nectarTS.resetEncoders();
        lastReady = false;  //  im hungry
        telemetryTimer.reset();
        loop.reset();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs.keySet()) hub.clearBulkCache();
        // controls
        boolean INTAKE = gamepad1.left_trigger > 0.2;
        boolean OUTTAKE = gamepad1.right_trigger > 0.2;
        boolean FEED = gamepad1.right_bumper;
        boolean ALIGN = gamepad1.left_bumper;
        boolean FLOWER = gamepad1.aWasPressed();
        boolean full = false;
        // updates
        profiler.reset();
        follower.update();  //  strawberry loendafe
        panelsRobot.draw(follower.pose());
        double followerMs = profiler.milliseconds();
        pollenSS.setOffset(Constants.POLLEN.shooter_offset);
        pollenTS.setOffset(Constants.POLLEN.turret_offset);
        nectarSS.setOffset(Constants.NECTAR.shooter_offset);
        nectarTS.setOffset(Constants.NECTAR.turret_offset);
        Pose previousTarget = target;
        robotZone.setPosition(follower.pose().x(), follower.pose().y());
        robotZone.setRotation(follower.pose().heading());
        if (robotZone.isInside(Constants.POSES.BOTTOM_ZONE)) target = alliance == enums.ALLIANCE.RED ? Constants.POSES.targets[2] : Constants.POSES.targets[3];
        else target = alliance == enums.ALLIANCE.RED ? Constants.POSES.targets[0] : Constants.POSES.targets[1];
        if (gamepad1.optionsWasPressed()) telemetryM.setDebug(debug = !debug);
        // auto align turrets
        if (Constants.TELEOP.alwaysAlignTurret) {
            pollenTS.align(target);
            nectarTS.align(target);
        }
        if (Constants.TELEOP.alwaysAlignShooter) {
            pollenSS.align(target);
            nectarSS.align(target); // shuttup
        }
        // align
        if (ALIGN) {
            if (!Constants.TELEOP.alwaysAlignTurret) {
                pollenTS.align(target);
                nectarTS.align(target);
            }
            if (!Constants.TELEOP.alwaysAlignShooter) {
                pollenSS.align(target);
                if (!Constants.TELEOP.pollenOnly) nectarSS.align(target);
            }
        } else if (!Constants.TELEOP.alwaysAlignShooter) {
            pollenSS.stopAligning();
            nectarSS.stopAligning();
        }
        profiler.reset();
        pollenSS.update(follower);
        double pollenSSMs = profiler.milliseconds();
        profiler.reset();
        pollenTS.update(follower);
        double pollenTSMs = profiler.milliseconds();
        profiler.reset();
        nectarSS.update(follower);
        double nectarSSMs = profiler.milliseconds();
        profiler.reset();
        nectarTS.update(follower);
        double nectarTSMs = profiler.milliseconds();
        boolean turretReady = turretReady(pollenTS)
                && (Constants.TELEOP.pollenOnly || turretReady(nectarTS));
        boolean ready = turretReady && pollenSS.isReady()
                && (Constants.TELEOP.pollenOnly || nectarSS.isReady());
        boolean keepFeeding = feeding && target == previousTarget && turretReady
                && canKeepFeeding(pollenSS)
                && (Constants.TELEOP.pollenOnly || canKeepFeeding(nectarSS));
        feeding = FEED && !OUTTAKE && (ready || keepFeeding);

        // drive
        profiler.reset();
        ManualDrive.driveOrHold(
                follower,
                -gamepad1.left_stick_y,  // forward
                -gamepad1.left_stick_x,  // lateral
                -gamepad1.right_stick_x // turn
        );
        double driveMs = profiler.milliseconds();
        // commands
        if (FLOWER) {
            if (Math.abs(flower.getPosition() - Constants.FLOWER.IDLE) < 0.001) flower.setPosition(Constants.FLOWER.DOWN);
            else flower.setPosition(Constants.FLOWER.IDLE);
        }
        stopper.setPosition(OUTTAKE || feeding ? Constants.STOPPER.OPEN : Constants.STOPPER.CLOSE);
        double intakePower = OUTTAKE ? -1 : ((INTAKE && !full) || feeding ? 1 : 0);
        intake.setPower(intakePower);
        transfer.setPower(intakePower);
        if (ready != lastReady) {
            if (ready) {
                gamepad1.rumble(0.8, 0.8, 1000);
                gamepad2.rumble(0.4, 0.4, 1000);
            } else {
                gamepad1.stopRumble();
                gamepad2.stopRumble();
            }
            lastReady = ready;
        }
        // second controller
        if (gamepad2.dpadRightWasPressed()) {
            Constants.NECTAR.turret_offset += 5;
            Constants.POLLEN.turret_offset += 5;
        } else if (gamepad2.dpadLeftWasPressed()) {
            Constants.NECTAR.turret_offset -= 5;
            Constants.POLLEN.turret_offset -= 5;
        } else if (gamepad2.dpadUpWasPressed()) {
            Constants.NECTAR.turret_offset += 10;
            Constants.POLLEN.turret_offset += 10;
        } else if (gamepad2.dpadDownWasPressed()) {
            Constants.NECTAR.turret_offset -= 10;
            Constants.POLLEN.turret_offset -= 10;
        }
        if (gamepad2.rightTriggerWasPressed()) {
            Constants.NECTAR.shooter_offset += 5;
            Constants.POLLEN.shooter_offset += 5;
        } else if (gamepad2.leftTriggerWasPressed()) {
            Constants.NECTAR.shooter_offset -= 5;
            Constants.POLLEN.shooter_offset -= 5;
        }
        // leds
        if (pollenSS.getStatus().equals(enums.shooter.ERROR) || nectarSS.getStatus().equals(enums.shooter.ERROR)) ledss.setColor(Constants.LED.ERROR);
        else if (pollenSS.getStatus().equals(enums.shooter.REVVING) || nectarSS.getStatus().equals(enums.shooter.REVVING)) ledss.setColor(Constants.LED.REVVING);
        else if (ready) ledss.setColor(Constants.LED.READY);
        else if (full) ledss.setColor(Constants.LED.FULL);
        else ledss.setColor(Constants.LED.IDLE);
        // debug leds
        if (pollenSS.getStatus().equals(enums.shooter.ERROR) || nectarSS.getStatus().equals(enums.shooter.ERROR)) {
            // flash amber
            debug_led_status = enums.DEBUG_LED_STATUS.FLASH_AMBER;
            if (flash.milliseconds() > 400) {
                flash.reset();
            } else if (flash.milliseconds() > 200) {
                debugR.setColor(enums.DEBUG_LED.RED);
                debugL.setColor(enums.DEBUG_LED.RED);
            } else {
                debugR.setColor(enums.DEBUG_LED.OFF);
                debugL.setColor(enums.DEBUG_LED.OFF);
            }
        } else if (Math.abs(flower.getPosition() - Constants.FLOWER.DOWN) < 0.001) {
            // flash red
            debug_led_status = enums.DEBUG_LED_STATUS.FLASH_RED;
            if (flash.milliseconds() > 400) {
                flash.reset();  // hi
            } else if (flash.milliseconds() > 200) {
                debugR.setColor(enums.DEBUG_LED.RED);
                debugL.setColor(enums.DEBUG_LED.RED);
            } else {
                debugR.setColor(enums.DEBUG_LED.OFF);
                debugL.setColor(enums.DEBUG_LED.OFF);
            }
        } else if (follower.holding()) {
            // flash green
            debug_led_status = enums.DEBUG_LED_STATUS.FLASH_GREEN;
            if (flash.milliseconds() > 500) {
                flash.reset();
            } else if (flash.milliseconds() > 250) {
                debugR.setColor(enums.DEBUG_LED.GREEN);
                debugL.setColor(enums.DEBUG_LED.GREEN);
            } else {
                debugR.setColor(enums.DEBUG_LED.OFF);
                debugL.setColor(enums.DEBUG_LED.OFF);
            }
        } else {
            // christmas
            debug_led_status = enums.DEBUG_LED_STATUS.CHRISTMAS;
            if (flash.milliseconds() > 800) {
                flash.reset();
            } else if (flash.milliseconds() > 400) {
                debugR.setColor(enums.DEBUG_LED.RED);
                debugL.setColor(enums.DEBUG_LED.GREEN);
            } else {
                debugR.setColor(enums.DEBUG_LED.GREEN);
                debugL.setColor(enums.DEBUG_LED.RED);
            }
        }
        // telemetry
        double loopMs = loop.milliseconds();
        loop.reset();
        if (telemetryTimer.milliseconds() >= 100) {
            telemetryM.addLine("LUNALA Team 35707");
            telemetryM.addData("Loop Time (ms)", loopMs);
            if (debug) {  // david ur a loser  nugget
                telemetryM.addLine(true, "------DEBUG------");
                telemetryM.addData(true, "Follower:", follower.pose());
                telemetryM.addData(true, "Aim target", target);
                telemetryM.addData(true, "Shot ready", ready);
                telemetryM.addData(true, "Feeding", feeding);
                telemetryM.addData(true, "stopper", stopper.getPosition());
                telemetryM.addData(true, "flower", flower.getPosition());
                telemetryM.addData(true, "debug leds status", debug_led_status);
                telemetryM.addData(true, "Follower ms", followerMs);
                telemetryM.addData(true, "Drive ms", driveMs);
                telemetryM.addData(true, "Pollen shooter ms", pollenSSMs);
                telemetryM.addData(true, "Pollen turret ms", pollenTSMs);
                telemetryM.addData(true, "Nectar shooter ms", nectarSSMs);
                telemetryM.addData(true, "Nectar turret ms", nectarTSMs);
                telemetryM.addLine(true, pollenSS.telemetry());
                telemetryM.addLine(true, nectarSS.telemetry());
                telemetryM.addLine(true, pollenTS.telemetry());
                telemetryM.addLine(true, nectarTS.telemetry());
                telemetryM.addLine(true, "------DEBUG------");
            }
            telemetryM.update();
            telemetryTimer.reset();
        }
    }

    private boolean turretReady(TurretSS turret) {
        return turret.getStatus() == enums.turret.ALIGNED || turret.getStatus() == enums.turret.ZERO;
    }

    private boolean canKeepFeeding(ShooterSS shooter) {
        if (shooter.isReady()) return true;
        if (!shooter.isAligning() || shooter.getStatus() == enums.shooter.ERROR) return false;
        double target = shooter.getTargetVelocity();
        double current = shooter.getCurrentVelocity();
        return target > 0 && current > 0 && current < target && target - current <= feedMaxDip;
    }

    @Override
    public void stop() {
        hubs.forEach(LynxModule::setBulkCachingMode);
        hubs.clear();
    }
}
