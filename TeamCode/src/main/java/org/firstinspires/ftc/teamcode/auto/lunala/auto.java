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
import org.firstinspires.ftc.teamcode.utils.PanelsRobot;
import org.firstinspires.ftc.teamcode.utils.TelemetryM;

import java.util.LinkedHashMap;
import java.util.Map;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.infinite;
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
    private final PanelsRobot panelsRobot = new PanelsRobot();
    private DcMotorEx shooterP, shooterN;
    private Caching.CachingDcMotorEx intake, transfer;
    private Caching.CachingServo stopper, flower;
    TelemetryM telemetryM;
    private final PolygonZone robotZone = new PolygonZone(18, 18);
    private Pose target;
    private final Map<LynxModule, LynxModule.BulkCachingMode> hubs = new LinkedHashMap<>();
    private final Prompter prompter = new Prompter(this);
    private final Timer flash = new Timer();
    private final Timer loopTime = new Timer();
    private final Timer telemetryTimer = new Timer();
    private final Timer shotReadyTime = new Timer();

    // subsystems
    LEDSS ledss, debugR, debugL;
    ShooterSS pollenSS, nectarSS;
    TurretSS pollenTS, nectarTS;

    private enums.ALLIANCE alliance;
    private enums.STARTING_POS startPos;
    private enums.AUTO auto;
    private boolean christmas = false;
    private boolean aligning;
    private boolean running;
    private boolean pollenOnly;
    private boolean parkOnly;
    private boolean feeding;
    private int shotNumber;
    private String shotStatus = "Waiting";
    public static boolean debug = true;

    // blue top two tip
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose blueTopStart = poseFactory.of(86.5, 133.3, 0);
    private final Pose blueTopShoot1Intake = poseFactory.of(132.5, 132.6, 1);
    private final Pose blueTopShoot2 = poseFactory.of(105.5, 15.5, 217);
    private final Pose blueTopFlower = poseFactory.of(93.5, 11.8, 270);
    private final Pose blueTopPark = poseFactory.of(126, 29, 223);

    // loading zone waypoints, with heading taken from the selected start pose
    private final Pose redTopPark = poseFactory.of(15.4, 112.5, 0);
    private final Pose blueBottomPark = poseFactory.of(126, 29, 180);

    @Override
    public void init() {
        panelsRobot.init();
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
        pollenOnly = Constants.TELEOP.pollenOnly;
        pollenSS.setIdle(Constants.POLLEN.idle);
        nectarSS.setIdle(pollenOnly ? 0 : Constants.NECTAR.idle);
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
                .prompt("auto", () -> {
                    if (parkOnlySelected(prompter.get("alliance"), prompter.get("start_pos"))) return null;
                    return new OptionPrompt<>("Select Auto", enums.AUTO.TWO_TIP, enums.AUTO.THREE_TIP);
                })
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
        parkOnly = parkOnlySelected(alliance, startPos);
        if (!parkOnly) auto = prompter.get("auto");

        int index = startPos == enums.STARTING_POS.TOP ? 0 : 2;
        if (alliance == enums.ALLIANCE.BLUE) index++;
        follower.setPose(twoTipSelected() ? twoTipPose(blueTopStart) : Constants.POSES.startPoses[index]);

        flash.reset();
        christmas = true;

        telemetryM.addLine("LUNALA Team 35707");
        telemetryM.addLine("INIT DONE!");
        telemetryM.addData("Alliance", alliance);
        telemetryM.addData("Starting pos", startPos);
        telemetryM.addData("Auto", parkOnly ? "Park Only" : auto);
        telemetryM.addData("follower", follower.pose());
        telemetryM.addData("Route", parkOnly
                ? (alliance == enums.ALLIANCE.RED ? "Red Top Park Only" : "Blue Bottom Park Only")
                : twoTipSelected()
                ? (alliance == enums.ALLIANCE.RED ? "Red Bottom Two Tip" : "Blue Top Two Tip")
                : "No route configured");
        if (!parkOnly) telemetryM.addData("Shooters", pollenOnly ? "Pollen" : "Pollen + Nectar");
        telemetryM.update();
    }

    @Override
    public void start() {
        if (alliance == null || startPos == null || (!parkOnly && auto == null)) {
            telemetryM.addLine("Complete the INIT selections before pressing Start.");
            telemetryM.update();  //  nugget
            requestOpModeStop();
            return;
        }

        if (!parkOnly && !twoTipSelected()) {
            telemetryM.addLine("No route configured for this selection.");
            telemetryM.update();
            requestOpModeStop();
            return;
        }

        flower.setPosition(Constants.FLOWER.IDLE);
        ledss.setColor(Constants.LED.IDLE);
        debugR.setColor(enums.DEBUG_LED.RED); // hi
        debugL.setColor(enums.DEBUG_LED.GREEN);

        if (!parkOnly) {
            pollenTS.resetEncoders();
            if (!pollenOnly) nectarTS.resetEncoders();
        }
        loopTime.reset();
        telemetryTimer.reset();
        running = true;
        schedule(parkOnly ? parkOnlyRoutine() : twoTipRoutine());
    }

    @Override
    public void loop() {
        if (!running) return;
        double loopMs = loopTime.milliseconds();
        loopTime.reset();
        for (LynxModule hub : hubs.keySet()) hub.clearBulkCache();

        follower.update();
        panelsRobot.draw(follower.pose());
        if (parkOnly) {
            Scheduler.execute();
            if (telemetryTimer.milliseconds() >= 200) {
                telemetryM.addData("Park following", follower.following());
                telemetryM.addData("Park pose", follower.pose());
                telemetryM.update();
                telemetryTimer.reset();
            }
            return;
        }
        if (aligning) {
            Pose pose = follower.pose();
            robotZone.setPosition(pose.x(), pose.y());
            robotZone.setRotation(pose.heading());
            int index = robotZone.isInside(Constants.POSES.BOTTOM_ZONE) ? 2 : 0;
            target = Constants.POSES.targets[alliance == enums.ALLIANCE.RED ? index : index + 1];

            pollenSS.setOffset(Constants.POLLEN.shooter_offset);
            pollenTS.setOffset(Constants.POLLEN.turret_offset);
            pollenSS.align(target);
            pollenTS.align(target);
            pollenTS.update(follower);
            if (!pollenOnly) {
                nectarSS.setOffset(Constants.NECTAR.shooter_offset);
                nectarTS.setOffset(Constants.NECTAR.turret_offset);
                nectarSS.align(target);
                nectarTS.align(target);
                nectarTS.update(follower);
            }
        }
        pollenSS.update(follower);
        if (!pollenOnly) nectarSS.update(follower);

        Scheduler.execute();
        if (debug && telemetryTimer.milliseconds() >= 200) {
            telemetryM.addData("Loop Time (ms)", loopMs);
            telemetryM.addData("Shot", shotNumber + " - " + shotStatus);
            telemetryM.addData("Feeding", feeding);
            telemetryM.addData("Pose", follower.pose());
            telemetryM.addData("Target", target);
            addShotTelemetry("Pollen", pollenSS, pollenTS);
            if (!pollenOnly) addShotTelemetry("Nectar", nectarSS, nectarTS);
            telemetryM.update();
            telemetryTimer.reset();
        }
    }

    private void addShotTelemetry(String name, ShooterSS shooter, TurretSS turret) {
        telemetryM.addData(name + " Target (ticks/sec)", shooter.getTargetVelocity());
        telemetryM.addData(name + " Actual (ticks/sec)", shooter.getCurrentVelocity());
        telemetryM.addData(name + " Hood", shooter.getTargetHood());
        telemetryM.addData(name + " Distance (in)", shooter.getDistance());
        telemetryM.addData(name + " Turret", turret.getStatus());
    }

    private boolean parkOnlySelected(enums.ALLIANCE side, enums.STARTING_POS position) {
        return (side == enums.ALLIANCE.RED && position == enums.STARTING_POS.TOP)
                || (side == enums.ALLIANCE.BLUE && position == enums.STARTING_POS.BOTTOM);
    }

    private Command parkOnlyRoutine() {
        boolean red = alliance == enums.ALLIANCE.RED;
        Pose start = Constants.POSES.startPoses[red ? 0 : 3];
        Pose park = red ? redTopPark : blueBottomPark;
        return followAtSpeed(follower, Paths.line(start, park).constant(start), 1);
    }

    private boolean twoTipSelected() {
        return auto == enums.AUTO.TWO_TIP
                && ((alliance == enums.ALLIANCE.BLUE && startPos == enums.STARTING_POS.TOP)
                || (alliance == enums.ALLIANCE.RED && startPos == enums.STARTING_POS.BOTTOM));
    }

    private Pose twoTipPose(Pose bluePose) {
        if (alliance == enums.ALLIANCE.BLUE) return bluePose;
        Pose redStart = Constants.POSES.startPoses[2];
        // Rotate the Blue Top route 180 degrees around the midpoint of the two starts.
        double heading = (bluePose.heading() + Math.PI) % (2 * Math.PI);
        if (heading < 0) heading += 2 * Math.PI;
        return new Pose(
                redStart.x() + (blueTopStart.x() - bluePose.x()),
                redStart.y() + (blueTopStart.y() - bluePose.y()),
                heading);
    }

    private Command twoTipRoutine() {
        Pose start = twoTipPose(blueTopStart);
        Pose shoot1Intake = twoTipPose(blueTopShoot1Intake);
        Pose shoot2 = twoTipPose(blueTopShoot2);
        Pose flowerPose = twoTipPose(blueTopFlower);
        Pose park = twoTipPose(blueTopPark);

        return sequential(
                // shoot and go intake
                instant(() -> flower.setPosition(Constants.FLOWER.DOWN)),
                instant(this::alignShooters),
                shoot(),
                instant(() -> flower.setPosition(Constants.FLOWER.IDLE)),
                instant(this::startIntake),
                followAtSpeed(follower, Paths.line(start, shoot1Intake)
                        .constant(shoot1Intake), 0.5).raceWith(waitMs(1500)),
                waitMs(800),
                instant(this::stopIntake),
                // move to shoot 2
                instant(this::alignShooters),
                followAtSpeed(follower, Paths.line(shoot1Intake, shoot2)
                        .linear(shoot1Intake, shoot2), 1),
                instant(() -> flower.setPosition(Constants.FLOWER.DOWN)),
                shoot(),
                // move to flower
                instant(this::startIntake),
                followAtSpeed(follower, Paths.line(shoot2, flowerPose)
                        .linear(shoot2, flowerPose), 0.8),
                waitMs(800),
                instant(this::stopIntake),
                // move to shoot 3
                instant(this::alignShooters),
                followAtSpeed(follower, Paths.line(flowerPose, shoot2)
                        .linear(flowerPose, shoot2), 1),
                instant(() -> flower.setPosition(Constants.FLOWER.IDLE)),
                shoot(),
                // park
                follow(follower, Paths.line(shoot2, park)
                        .linear(shoot2, park))
        );
    }

    private void alignShooters() {
        aligning = true;
    }

    private boolean turretReady(TurretSS turret) {
        return turret.getStatus() == enums.turret.ALIGNED || turret.getStatus() == enums.turret.ZERO;
    }

    private boolean shootersReady() {
        return pollenSS.isReady() && turretReady(pollenTS)
                && (pollenOnly || (nectarSS.isReady() && turretReady(nectarTS)));
    }

    private boolean shotSettled() {
        if (!shootersReady()) {
            shotReadyTime.reset();
            return false;
        }
        return shotReadyTime.milliseconds() >= 1010;
    }

    private void updateFeed() {
        boolean ready = shootersReady();
        shotStatus = ready ? "Feeding" : "Recovering";
        if (ready == feeding) return;
        feeding = ready;
        if (feeding) {
            stopper.setPosition(Constants.STOPPER.OPEN);
            intake.setPower(1);
            transfer.setPower(1);
        } else {
            stopIntake();
        }
    }

    private Command shoot() {
        return sequential(
                instant(() -> {
                    shotNumber++;
                    shotStatus = "Settling";
                    shotReadyTime.reset();
                }),
                race(waitUntil(this::shotSettled), waitMs(3510)),
                conditional(this::shotSettled,
                        race(waitMs(3000), infinite(this::updateFeed)),
                        instant(() -> shotStatus = "Skipped - readiness timeout")),
                instant(() -> {
                    stopIntake();
                    feeding = false;
                    aligning = false;
                    pollenSS.stopAligning();
                    if (!pollenOnly) nectarSS.stopAligning();
                    if (!shotStatus.startsWith("Skipped")) shotStatus = "Feed window ended";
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
            if (running && follower != null) {
                Constants.AUTO.lastPose = follower.pose();
                Constants.AUTO.alliance = alliance;
            }
        } finally {
            hubs.forEach(LynxModule::setBulkCachingMode);
            hubs.clear();
        }
    }
}
