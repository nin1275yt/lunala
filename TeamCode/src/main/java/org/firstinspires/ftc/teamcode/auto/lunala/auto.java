package org.firstinspires.ftc.teamcode.auto.lunala;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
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
import org.firstinspires.ftc.teamcode.utils.TelemetryM;

import java.util.LinkedHashMap;
import java.util.Map;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Configurable
@Autonomous(name = "auto", group = ".ftc35707")
public class auto extends OpMode {
    private Follower follower;
    private DcMotorEx shooterP, shooterN;
    private Caching.CachingDcMotorEx intake, transfer;
    private Caching.CachingServo stopper, flower;
    private DigitalChannel bb, cL, cR;
    TelemetryM telemetryM;
    private final PolygonZone robotZone = new PolygonZone(18, 18);
    private Pose target;
    private final Map<LynxModule, LynxModule.BulkCachingMode> hubs = new LinkedHashMap<>();
    private final Prompter prompter = new Prompter(this);
    private final Timer flash = new Timer();

    // subsystems
    LEDSS ledss, debugR, debugL;
    ShooterSS pollenSS, nectarSS;
    TurretSS pollenTS, nectarTS;

    private enums.ALLIANCE alliance;
    private enums.STARTING_POS startPos;
    private enums.AUTO auto;
    private boolean christmas = false;
    public static boolean debug = true;

    // blue top two tip
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose blueTopStart = poseFactory.of(86.5, 133.3, 0);
    private final Pose blueTopShoot1Intake = poseFactory.of(132.5, 132.6, 1);
    private final Pose blueTopShoot2 = poseFactory.of(105.5, 15.5, 217);
    private final Pose blueTopFlower = poseFactory.of(93.5, 11.8, 270);
    private final Pose blueTopPark = poseFactory.of(126, 29, 223);

    @Override
    public void init() {
        Scheduler.reset();

        // motors
        shooterP = hardwareMap.get(DcMotorEx.class, "shooterP");
        shooterN = hardwareMap.get(DcMotorEx.class, "shooterN");
        intake = new Caching.CachingDcMotorEx(hardwareMap.get(DcMotorEx.class, "intake"));
        transfer = new Caching.CachingDcMotorEx(hardwareMap.get(DcMotorEx.class, "transfer"));

        // servos
        Servo hoodP = new Caching.CachingServo(hardwareMap.get(Servo.class, "hoodP"));
        Servo hoodN = new Caching.CachingServo(hardwareMap.get(Servo.class, "hoodN"));
        stopper = new Caching.CachingServo(hardwareMap.get(Servo.class, "stopper"));
        flower = new Caching.CachingServo(hardwareMap.get(Servo.class, "flower"));
        Servo leds = new Caching.CachingServo(hardwareMap.get(Servo.class, "leds"));
        CombinedServo turretP = new CombinedServo(
                new Caching.CachingServo(hardwareMap.get(Servo.class, "turretP1")),
                new Caching.CachingServo(hardwareMap.get(Servo.class, "turretP2")));
        CombinedServo turretN = new CombinedServo(
                new Caching.CachingServo(hardwareMap.get(Servo.class, "turretN1")),
                new Caching.CachingServo(hardwareMap.get(Servo.class, "turretN2")));

        // sensors and telemetry
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        bb = hardwareMap.get(DigitalChannel.class, "bb");
        cL = hardwareMap.get(DigitalChannel.class, "cL");
        cR = hardwareMap.get(DigitalChannel.class, "cR");
        bb.setMode(DigitalChannel.Mode.INPUT);
        MultipleTelemetry telemetry = new MultipleTelemetry(
                this.telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        telemetryM = new TelemetryM(telemetry, debug);

        // directions and modes
        shooterP.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // limits
        hoodP.scaleRange(Constants.POLLEN.hoodRange[0], Constants.POLLEN.hoodRange[1]);
        hoodN.scaleRange(Constants.NECTAR.hoodRange[0], Constants.NECTAR.hoodRange[1]);
        flower.scaleRange(Constants.FLOWER.range[0], Constants.FLOWER.range[1]);
        stopper.scaleRange(Constants.STOPPER.range[0], Constants.STOPPER.range[1]);

        // subsystems
        ledss = new LEDSS(leds);
        debugL = new LEDSS(hardwareMap.get(DigitalChannel.class, "redL"),
                hardwareMap.get(DigitalChannel.class, "greenL"));
        debugR = new LEDSS(hardwareMap.get(DigitalChannel.class, "redR"),
                hardwareMap.get(DigitalChannel.class, "greenR"));
        pollenSS = new ShooterSS(follower, shooterP, Constants.POLLEN.tune, hoodP,
                -4.58, 0, Constants.POLLEN.shooter_offset);
        nectarSS = new ShooterSS(follower, shooterN, Constants.NECTAR.tune, hoodN,
                3.53, 0, Constants.NECTAR.shooter_offset);
        pollenTS = new TurretSS(follower, turretP, hardwareMap.get(DcMotor.class, "leftRear"),
                -4.58, 0, Constants.POLLEN.turret_offset);
        nectarTS = new TurretSS(follower, turretN, hardwareMap.get(DcMotor.class, "rightRear"),
                3.53, 0, Constants.NECTAR.turret_offset);

        // init positions
        pollenSS.setIdle(900);
        nectarSS.setIdle(900);
        // pollenSS.setOffset(5);
        // nectarSS.setOffset(5);
        pollenSS.setLUT(Constants.POLLEN.shooterLUT(), Constants.POLLEN.hoodLUT());
        nectarSS.setLUT(Constants.NECTAR.shooterLUT(), Constants.NECTAR.hoodLUT());
        intake.setPower(0);
        transfer.setPower(0);
        flower.setPosition(Constants.FLOWER.INIT);
        stopper.setPosition(Constants.STOPPER.CLOSE);
        ledss.setColor(Constants.LED.INIT);
        debugR.setColor(enums.DEBUG_LED.AMBER);
        debugL.setColor(enums.DEBUG_LED.AMBER);

        prompter.prompt("alliance", new OptionPrompt<>("Select Alliance",
                        enums.ALLIANCE.RED, enums.ALLIANCE.BLUE))
                .prompt("start_pos", new OptionPrompt<>("Starting Position",
                        enums.STARTING_POS.TOP, enums.STARTING_POS.BOTTOM))
                .prompt("auto", new OptionPrompt<>("Select Auto",
                        enums.AUTO.TWO_TIP, enums.AUTO.THREE_TIP))
                .onComplete(this::onPromptsComplete);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hubs.put(hub, hub.getBulkCachingMode());
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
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

    public void onPromptsComplete() {
        alliance = prompter.get("alliance");
        startPos = prompter.get("start_pos");
        auto = prompter.get("auto");

        int index = startPos == enums.STARTING_POS.TOP ? 0 : 2;
        if (alliance == enums.ALLIANCE.BLUE) index++;
        follower.setPose(blueTopTwoTip() ? blueTopStart : Constants.POSES.startPoses[index]);

        flash.reset();
        christmas = true;

        telemetryM.addLine("LUNALA Team 35707");
        telemetryM.addLine("INIT DONE!");
        telemetryM.addData("Alliance", alliance);
        telemetryM.addData("Starting pos", startPos);
        telemetryM.addData("Auto", auto);
        telemetryM.addData("follower", follower.pose());
        telemetryM.addLine(pollenSS.telemetry());
        telemetryM.addLine(nectarSS.telemetry());
        telemetryM.addLine(pollenTS.telemetry());
        telemetryM.addLine(nectarTS.telemetry());
        telemetryM.addData("Route", blueTopTwoTip() ? "Blue Top Two Tip" : "No route configured");
        telemetryM.update();
    }

    @Override
    public void start() {
        if (alliance == null || startPos == null || auto == null) {
            telemetryM.addLine("Complete all three INIT selections before pressing Start.");
            telemetryM.update();
            requestOpModeStop();
            return;
        }

        if (!blueTopTwoTip()) {
            telemetryM.addLine("No route configured for this selection.");
            telemetryM.update();
            requestOpModeStop();
            return;
        }

        flower.setPosition(Constants.FLOWER.IDLE);
        ledss.setColor(Constants.LED.IDLE);
        debugR.setColor(enums.DEBUG_LED.RED);
        debugL.setColor(enums.DEBUG_LED.GREEN);

        schedule(blueTopTwoTipRoutine());
    }

    @Override
    public void loop() {
        if (!blueTopTwoTip()) return;
        for (LynxModule hub : hubs.keySet()) hub.clearBulkCache();

        follower.update();
        pollenSS.update(follower);
        pollenTS.update(follower);
        nectarSS.update(follower);
        nectarTS.update(follower);
        robotZone.setPosition(follower.pose().x(), follower.pose().y());
        robotZone.setRotation(follower.pose().heading());
        if (robotZone.isInside(Constants.POSES.BOTTOM_ZONE)) target = alliance == enums.ALLIANCE.RED ? Constants.POSES.targets[2] : Constants.POSES.targets[3];
        else target = alliance == enums.ALLIANCE.RED ? Constants.POSES.targets[0] : Constants.POSES.targets[1];
        pollenTS.align(target);
        nectarTS.align(target);

        Scheduler.execute();
    }

    private boolean blueTopTwoTip() {
        return alliance == enums.ALLIANCE.BLUE
                && startPos == enums.STARTING_POS.TOP
                && auto == enums.AUTO.TWO_TIP;
    }

    private Command blueTopTwoTipRoutine() {
        return sequential(
                // shoot and go intake
                instant(() -> flower.setPosition(Constants.FLOWER.DOWN)),
                instant(this::alignShooters),
                shoot(),
                instant(() -> flower.setPosition(Constants.FLOWER.IDLE)),
                instant(this::startIntake),
                followAtSpeed(follower, Paths.line(blueTopStart, blueTopShoot1Intake)
                        .constant(blueTopShoot1Intake), 0.5),
                waitMs(800),
                instant(this::stopIntake),
                // move to shoot 2
                instant(this::alignShooters),
                followAtSpeed(follower, Paths.line(blueTopShoot1Intake, blueTopShoot2)
                        .linear(blueTopShoot1Intake, blueTopShoot2), 1),
                instant(() -> flower.setPosition(Constants.FLOWER.DOWN)),
                shoot(),
                // move to flower
                instant(this::startIntake),
                followAtSpeed(follower, Paths.line(blueTopShoot2, blueTopFlower)
                        .linear(blueTopShoot2, blueTopFlower), 0.8),
                waitMs(800),
                instant(this::stopIntake),
                // move to shoot 3
                instant(this::alignShooters),
                followAtSpeed(follower, Paths.line(blueTopFlower, blueTopShoot2)
                        .linear(blueTopFlower, blueTopShoot2), 1),
                instant(() -> flower.setPosition(Constants.FLOWER.IDLE)),
                shoot(),
                // park
                follow(follower, Paths.line(blueTopShoot2, blueTopPark)
                        .linear(blueTopShoot2, blueTopPark))
        );
    }

    private void alignShooters() {
        pollenSS.align(target);
        nectarSS.align(target);
    }

    private boolean shootersReady() {
        return pollenSS.isReady() && nectarSS.isReady();
    }

    private Command shoot() {
        return sequential(
                race(waitUntil(this::shootersReady), waitMs(2500)),
                conditional(this::shootersReady, sequential(
                        waitMs(1010),
                        conditional(this::shootersReady, sequential(
                                instant(() -> {
                                    stopper.setPosition(Constants.STOPPER.OPEN);
                                    intake.setPower(1);
                                    transfer.setPower(1);
                                }),
                                waitMs(1300)
                        ), instant(() -> {}))
                ), instant(() -> {})),
                instant(() -> {
                    stopIntake();
                    pollenSS.stopAligning();
                    nectarSS.stopAligning();
                })
        );
    }

    private void startIntake() {
        stopper.setPosition(Constants.STOPPER.CLOSE);
        intake.setPower(1);
        transfer.setPower(1);
    }

    private void stopIntake() {
        stopper.setPosition(Constants.STOPPER.CLOSE);
        intake.setPower(0);
        transfer.setPower(0);
    }
    private Command followAtSpeed(Follower follower, Path path, double speed) {
        return follow(follower, path.with(
                org.firstinspires.ftc.teamcode.pedro.Constants.foresightConfig.maxPathSpeed.at(speed)));
    }

    @Override
    public void stop() {
        try {
            if (stopper != null) stopper.setPosition(Constants.STOPPER.CLOSE);
            if (intake != null) intake.setPower(0);
            if (transfer != null) transfer.setPower(0);
            if (shooterP != null) shooterP.setPower(0);
            if (shooterN != null) shooterN.setPower(0);
            Scheduler.reset();
            Constants.AUTO.lastPose = follower.pose();
            Constants.AUTO.alliance = alliance;
        } finally {
            hubs.forEach(LynxModule::setBulkCachingMode);
            hubs.clear();
        }
    }
}
