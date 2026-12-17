package org.firstinspires.ftc.teamcode.auto.lunala;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(86.5, 133.3, 0);
    private final Pose shoot1intake = poseFactory.of(132.5, 132.6, 1);
    private final Pose shoot2Start = poseFactory.of(132.5, 132.6, 1);
    private final Pose shoot2 = poseFactory.of(105.5, 15.5, 217);
    private final Pose flowerStart = poseFactory.of(105.5, 15.5, 217);
    private final Pose flower = poseFactory.of(93.5, 11.8, 270);
    private final Pose shoot3Start = poseFactory.of(93.5, 11.8, 270);
    private final Pose shoot3 = poseFactory.of(105.5, 15.5, 217);
    private final Pose parkStart = poseFactory.of(105.5, 15.5, 217);
    private final Pose park = poseFactory.of(126, 29, 223);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, shoot1intake()),
                follow(follower, shoot2()),
                follow(follower, flower()),
                follow(follower, shoot3()),
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path shoot1intake() {
        return Paths.line(start, shoot1intake).constant(shoot1intake);
    }

    public Path shoot2() {
        return Paths.line(shoot2Start, shoot2).linear(shoot2Start, shoot2);
    }

    public Path flower() {
        return Paths.line(flowerStart, flower).linear(flowerStart, flower);
    }

    public Path shoot3() {
        return Paths.line(shoot3Start, shoot3).linear(shoot3Start, shoot3);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }
}
