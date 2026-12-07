package org.firstinspires.ftc.teamcode.RobotSystems;

import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.HiveTarget;
import org.firstinspires.ftc.teamcode.Util.HiveColor;

/**
 * Turns the SHOOTER side toward our HIVE CELL.
 *
 * Where to point: once the localizer is locked, from the (smoothed) field
 * pose to the CELL's field point; that doesn't jump with camera noise and
 * keeps working when the camera loses the tags. Before the first lock, from
 * the camera bearing, low-pass filtered.
 *
 * How to turn: Pedro's headingLock, plus a small minimum push that ramps in
 * with the error, and a deadband where the turn is exactly 0. This stops the
 * left-right hunting at the end.
 */
public class AutoAim {

    private final PIDController headingController =
            new PIDController(AutoAimConfig.headingKP, 0, AutoAimConfig.headingKD);

    private double aimX, aimY;
    private boolean seenCell = false;
    private boolean lastCellAudience = true;

    private Double desiredHeading = null; // field radians, where the robot should point
    private Double targetHeading = null;  // = desiredHeading while aiming, else null
    private String source = "-";

    /** Start of the match: aim at our HIVE's center until a CELL is seen. */
    public void reset(HiveColor alliance) {
        aimX = HiveField.cellX(alliance);
        aimY = HiveField.pivotY();
        seenCell = false;
        desiredHeading = null;
        targetHeading = null;
        headingController.reset();
    }

    /** Compute where the robot should point. Call every loop. */
    public void update(HiveTarget target, HiveColor alliance, Pose pose,
                       boolean localized, double aimOffsetDeg) {
        if (target != null) {
            aimX = HiveField.cellX(alliance);
            aimY = HiveField.cellY(target.audienceSide);
            lastCellAudience = target.audienceSide;
            seenCell = true;
        }

        double trim = Math.toRadians(aimOffsetDeg);
        double shooter = Math.toRadians(AutoAimConfig.shooterAngleDeg);

        if (target != null && !localized) {
            // Not locked yet: camera bearing, smoothed so noise doesn't steer
            double fromCamera = AprilTagSystem.wrap(
                    pose.heading() + Math.toRadians(target.bearingDeg) + trim - shooter);
            if (desiredHeading == null) {
                desiredHeading = fromCamera;
            } else {
                double a = AutoAimConfig.aimCameraSmoothing;
                desiredHeading = AprilTagSystem.wrap(desiredHeading
                        + a * AprilTagSystem.wrap(fromCamera - desiredHeading));
            }
            source = "camera";
        } else if (localized || (AutoAimConfig.odometryFallback && seenCell)) {
            desiredHeading = AprilTagSystem.wrap(
                    Math.atan2(aimY - pose.y(), aimX - pose.x()) + trim - shooter);
            source = target != null ? "localized (camera on)" : "odometry";
        } else if (AutoAimConfig.odometryFallback) {
            desiredHeading = AprilTagSystem.wrap(
                    Math.atan2(aimY - pose.y(), aimX - pose.x()) + trim - shooter);
            source = "field (not seen yet)";
        } else {
            desiredHeading = null;
            source = "-";
        }
    }

    /**
     * Turn power for this loop, or null when not aiming (use the stick).
     * Uses Pedro's headingLock in Pedro's raw heading frame.
     */
    public Double turn(boolean aiming, Follower follower, HiveLocalizer localizer,
                       Pose pose, double forward, double strafe) {
        if (!aiming || desiredHeading == null) {
            if (targetHeading != null) {
                targetHeading = null;
                headingController.reset();
            }
            return null;
        }
        targetHeading = desiredHeading;

        headingController.kP = AutoAimConfig.headingKP;
        headingController.kD = AutoAimConfig.headingKD;
        double turn = ManualDrive.headingLock(
                follower,
                headingController,
                new DrivePowers(forward, strafe, 0),
                localizer.toPedroHeading(targetHeading)).turn();

        double err = AprilTagSystem.wrap(targetHeading - pose.heading());
        double errDeg = Math.abs(Math.toDegrees(err));

        // Close enough: don't touch it (no hunting)
        if (errDeg <= AutoAimConfig.aimDeadbandDeg) {
            return 0.0;
        }

        // Minimum push to beat friction, growing smoothly with the error
        double ramp = Math.min(1.0,
                (errDeg - AutoAimConfig.aimDeadbandDeg) / Math.max(0.1, AutoAimConfig.ksRampDeg));
        turn += Math.signum(err) * AutoAimConfig.headingKS * ramp;

        return Math.max(-AutoAimConfig.maxTurn, Math.min(AutoAimConfig.maxTurn, turn));
    }

    public boolean isOnTarget(Pose pose) {
        return desiredHeading != null && Math.abs(Math.toDegrees(
                AprilTagSystem.wrap(desiredHeading - pose.heading()))) < AutoAimConfig.toleranceDeg;
    }

    public double getAimX() { return aimX; }
    public double getAimY() { return aimY; }
    public boolean hasSeenCell() { return seenCell; }
    public boolean lastCellAudience() { return lastCellAudience; }
    public Double getDesiredHeading() { return desiredHeading; }
    public Double getTargetHeading() { return targetHeading; }
    public String getSource() { return source; }
}
