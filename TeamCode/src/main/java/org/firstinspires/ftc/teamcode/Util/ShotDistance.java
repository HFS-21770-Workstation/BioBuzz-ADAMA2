package org.firstinspires.ftc.teamcode.Util;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.HiveTarget;
import org.firstinspires.ftc.teamcode.RobotSystems.AutoAim;

/**
 * Smoothed distance to the CELL, inches: from the camera when it sees the
 * CELL, else from the field pose. Null until the CELL has been seen once.
 */
public class ShotDistance {

    private Double distanceIn = null;
    private String source = "-";

    public Double update(HiveTarget target, AutoAim aim, Pose pose) {
        double d;
        if (target != null) {
            d = target.distanceIn;
            source = "camera";
        } else if (aim.hasSeenCell()) {
            d = Math.hypot(aim.getAimX() - pose.x(), aim.getAimY() - pose.y());
            source = "odometry";
        } else {
            return distanceIn;
        }
        distanceIn = distanceIn == null ? d : distanceIn + 0.2 * (d - distanceIn);
        return distanceIn;
    }

    public Double get() { return distanceIn; }
    public String getSource() { return source; }
}
