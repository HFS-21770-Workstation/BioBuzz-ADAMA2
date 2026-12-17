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
 * Where to point: while the camera sees the tags, straight at them (smoothed).
 * When it doesn't, from the field pose to the CELL's field point.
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

    // Camera help on top of the Pedro aim: filtered difference between what
    // the camera says and what the field pose says (radians)
    private double cameraCorrection = 0;
    private long lastFrameId = -1;
    private long lastCameraNanos = 0;

    /** Start of the match: aim at our HIVE's center until a CELL is seen. */
    public void reset(HiveColor alliance) {
        aimX = HiveField.cellX(alliance);
        aimY = HiveField.pivotY();
        seenCell = false;
        desiredHeading = null;
        targetHeading = null;
        cameraCorrection = 0;
        headingController.reset();
    }

    /** Forget the camera correction (the position was just re-set with B). */
    public void clearCameraCorrection() {
        cameraCorrection = 0;
    }

    /** Compute where the robot should point. Call every loop. */
    public void update(HiveTarget target, HiveColor alliance, Pose pose,
                       boolean localized, double aimOffsetDeg, double turnRateRad) {
        if (target != null) {
            // The other CELL has its own geometry: start over
            if (seenCell && target.audienceSide != lastCellAudience) cameraCorrection = 0;
            aimX = HiveField.cellX(alliance);
            aimY = HiveField.cellY(target.audienceSide);
            lastCellAudience = target.audienceSide;
            seenCell = true;
        }

        double trim = Math.toRadians(aimOffsetDeg);
        double shooter = Math.toRadians(AutoAimConfig.shooterAngleDeg);

        boolean useCamera = target != null && (AutoAimConfig.aimCameraFirst || !localized);
        if (useCamera) {
            // Aim at what the camera sees. While turning fast the image is late,
            // so keep the previous direction (it is a field heading, still valid).
            boolean turningFast = desiredHeading != null && Math.abs(Math.toDegrees(turnRateRad))
                    > AutoAimConfig.aimCameraMaxTurnDegPerSec;
            double fromCamera = AprilTagSystem.wrap(
                    pose.heading() + Math.toRadians(target.bearingDeg) + trim - shooter);
            if (desiredHeading == null) {
                desiredHeading = fromCamera;
            } else if (!turningFast) {
                double a = AutoAimConfig.aimCameraSmoothing;
                desiredHeading = AprilTagSystem.wrap(desiredHeading
                        + a * AprilTagSystem.wrap(fromCamera - desiredHeading));
            }
            source = "camera";
            lastCameraNanos = System.nanoTime();
        } else if (AutoAimConfig.aimCameraFirst && desiredHeading != null
                && System.nanoTime() - lastCameraNanos < AutoAimConfig.aimCameraHoldMs * 1_000_000L) {
            source = "camera (held)"; // tags lost for a moment: don't jump
        } else if (localized || (AutoAimConfig.odometryFallback && seenCell)) {
            double toCell = Math.atan2(aimY - pose.y(), aimX - pose.x());
            updateCameraCorrection(target, pose, toCell, turnRateRad);
            desiredHeading = AprilTagSystem.wrap(toCell
                    + cameraCorrection * AutoAimConfig.aimCameraWeight + trim - shooter);
            source = target != null ? "pedro + camera" : "odometry";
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
     * While the camera sees the CELL, slowly learn how far the Pedro aim is
     * from the camera's direction. Filtered, once per frame, and only while
     * turning slowly (the image is a few tens of ms old), so camera noise
     * doesn't make the robot hunt. Fades out after the camera is lost.
     */
    private void updateCameraCorrection(HiveTarget target, Pose pose,
                                        double toCell, double turnRateRad) {
        long now = System.nanoTime();
        if (target == null) {
            if (now - lastCameraNanos > AutoAimConfig.aimCameraHoldMs * 1_000_000L) {
                cameraCorrection *= 0.97;
            }
            return;
        }
        lastCameraNanos = now;
        if (target.frameId == lastFrameId) return;
        lastFrameId = target.frameId;
        if (Math.abs(Math.toDegrees(turnRateRad)) > AutoAimConfig.aimCameraMaxTurnDegPerSec) return;

        double diff = AprilTagSystem.wrap(
                pose.heading() + Math.toRadians(target.bearingDeg) - toCell);
        if (Math.abs(Math.toDegrees(diff)) > AutoAimConfig.aimCameraGateDeg) return; // bad frame
        cameraCorrection += AutoAimConfig.aimCameraGain
                * AprilTagSystem.wrap(diff - cameraCorrection);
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
    public double getCameraCorrectionDeg() { return Math.toDegrees(cameraCorrection); }
}
