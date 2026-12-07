package org.firstinspires.ftc.teamcode.Util;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.RobotSystems.AutoAim;
import org.firstinspires.ftc.teamcode.RobotSystems.HiveField;

/** Draws the robot, its heading, the aim point and the desired heading on the Panels field. */
public class FieldDrawer {

    private static final String CLEAR = PanelsField.INSTANCE.getTRANSPARENT();
    private static final double ROBOT_RADIUS_IN = 9;

    private final FieldManager field;

    public FieldDrawer() {
        field = PanelsField.INSTANCE.getField();
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
    }

    /**
     * Autonomous view: every path as a line (one color each), dots at their
     * ends, and the robot. Coordinates are the paths' own (field) coordinates.
     */
    public void drawPaths(Pose robot, Path... paths) {
        String[] colors = {"#1D9E75", "#EF9F27", "#7F77DD", "#D4537E"};
        for (int i = 0; i < paths.length; i++) {
            String color = colors[i % colors.length];
            field.setStyle(CLEAR, color, 1.5);
            Pose previous = paths[i].get(0);
            for (int k = 1; k <= 30; k++) {
                Pose next = paths[i].get(k / 30.0);
                field.moveCursor(previous.x(), previous.y());
                field.line(next.x(), next.y());
                previous = next;
            }
            field.setStyle(color, color, 1);
            field.moveCursor(previous.x(), previous.y());
            field.circle(2);
        }

        field.setStyle(CLEAR, "#E24B4A", 1.5);
        field.moveCursor(robot.x(), robot.y());
        field.circle(ROBOT_RADIUS_IN);
        field.moveCursor(robot.x(), robot.y());
        field.line(robot.x() + ROBOT_RADIUS_IN * 1.6 * Math.cos(robot.heading()),
                robot.y() + ROBOT_RADIUS_IN * 1.6 * Math.sin(robot.heading()));

        field.update();
    }

    /** Pose and aim point come in Pedro coordinates; drawn in field coordinates. */
    public void draw(Pose pedroPose, HiveColor alliance, AutoAim aim) {
        String allianceColor = alliance == HiveColor.RED ? "#E24B4A" : "#378ADD";
        Pose p = new Pose(HiveField.pedroToFieldX(pedroPose.x()),
                HiveField.pedroToFieldY(pedroPose.y()), pedroPose.heading());
        double aimX = HiveField.pedroToFieldX(aim.getAimX());
        double aimY = HiveField.pedroToFieldY(aim.getAimY());
        Double targetHeading = aim.getTargetHeading();

        // Aim point (CELL) - filled once the camera has seen it
        field.setStyle(aim.hasSeenCell() ? "#EF9F27" : CLEAR, "#EF9F27", 1);
        field.moveCursor(aimX, aimY);
        field.circle(4);

        // Aim line from robot to the point while RB is held
        if (targetHeading != null) {
            field.setStyle(CLEAR, "#7F77DD", 1);
            field.moveCursor(p.x(), p.y());
            field.line(aimX, aimY);
        }

        // Robot body
        field.setStyle(CLEAR, allianceColor, 1.5);
        field.moveCursor(p.x(), p.y());
        field.circle(ROBOT_RADIUS_IN);

        // Heading line
        field.setStyle(CLEAR, allianceColor, 1.5);
        field.moveCursor(p.x(), p.y());
        field.line(p.x() + ROBOT_RADIUS_IN * 1.6 * Math.cos(p.heading()),
                p.y() + ROBOT_RADIUS_IN * 1.6 * Math.sin(p.heading()));

        // Desired heading: long green line with a dot at the tip.
        // Bright while RB is held (Pedro is turning to it), faint otherwise.
        Double aimAt = targetHeading != null ? targetHeading : aim.getDesiredHeading();
        if (aimAt != null) {
            String color = targetHeading != null ? "#1D9E75" : "#9FE1CB";
            double len = ROBOT_RADIUS_IN * 3.5;
            double tipX = p.x() + len * Math.cos(aimAt);
            double tipY = p.y() + len * Math.sin(aimAt);
            field.setStyle(CLEAR, color, 2);
            field.moveCursor(p.x(), p.y());
            field.line(tipX, tipY);
            field.setStyle(color, color, 1);
            field.moveCursor(tipX, tipY);
            field.circle(1.5);
        }

        field.update();
    }
}
