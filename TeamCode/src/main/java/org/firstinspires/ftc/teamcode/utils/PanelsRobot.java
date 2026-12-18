package org.firstinspires.ftc.teamcode.utils;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

public class PanelsRobot {
    private static final double ROBOT_RADIUS = 9;
    private static final double UPDATE_MS = 100;
    private final ElapsedTime timer = new ElapsedTime();
    private final Style robotStyle = new Style("", "#3F51B5", 0.75);
    private FieldManager field;

    public void init() {
        field = PanelsField.INSTANCE.getField();
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        timer.reset();
    }

    public void draw(Pose pose) {
        if (timer.milliseconds() < UPDATE_MS) return;
        timer.reset();

        field.setStyle(robotStyle);
        field.moveCursor(pose.x(), pose.y());
        field.circle(ROBOT_RADIUS);
        field.moveCursor(pose.x(), pose.y());
        field.line(
                pose.x() + ROBOT_RADIUS * Math.cos(pose.heading()),
                pose.y() + ROBOT_RADIUS * Math.sin(pose.heading()));
        field.update();
    }
}
