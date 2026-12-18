package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;

import org.firstinspires.ftc.teamcode.utils.MultipleTelemetry;
import org.firstinspires.ftc.teamcode.utils.PanelsRobot;
import org.firstinspires.ftc.teamcode.utils.TelemetryM;
import org.firstinspires.ftc.teamcode.config.lunala.Constants;


@Configurable
@Utility(name = "Position tracking odometry")
public class posTracking extends OpMode {
    public static int index = 1;
    public static double startPosX = Constants.POSES.startPoses[index].x();
    public static double startPosY = Constants.POSES.startPoses[index].y();
    public static double startPosRotation = Math.toDegrees(Constants.POSES.startPoses[index].heading());
    private final Pose startPos = new Pose(startPosX, startPosY, Math.toRadians(startPosRotation)); // start Pos
    private Follower follower;
    private final PanelsRobot panelsRobot = new PanelsRobot();
    static TelemetryM telemetryM;

    @Override
    public void init() {
        panelsRobot.init();
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        follower.setPose(startPos);
        MultipleTelemetry telemetry = new MultipleTelemetry(this.telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        telemetryM = new TelemetryM(telemetry, false);
    }

    @Override
    public void loop() {
        follower.update();
        panelsRobot.draw(follower.pose());
        // telemetry for debugging
        telemetryM.addData("x", follower.pose().x());
        telemetryM.addData("y", follower.pose().y());
        telemetryM.addData("heading", Math.toDegrees(follower.pose().heading()));
        telemetryM.update();
    }
}