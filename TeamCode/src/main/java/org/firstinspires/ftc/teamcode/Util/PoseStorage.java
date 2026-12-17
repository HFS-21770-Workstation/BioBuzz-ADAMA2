package org.firstinspires.ftc.teamcode.Util;

import com.pedropathing.math.Pose;

/**
 * The robot position, kept between OpModes (autonomous -> TeleOp).
 * Always in FIELD coordinates, like the autonomous paths.
 * It stays until the robot app restarts. null = nothing saved.
 */
public final class PoseStorage {
    private PoseStorage() {}

    public static Pose fieldPose = null;
}
