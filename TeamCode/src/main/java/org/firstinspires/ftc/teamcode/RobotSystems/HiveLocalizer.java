package org.firstinspires.ftc.teamcode.RobotSystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.HiveTarget;

import java.util.ArrayDeque;
import java.util.ArrayList;

/**
 * Robot position on the field: Pedro/Pinpoint is the main source, the
 * Limelight slowly corrects it.
 *
 * The correction is a software offset on top of Pedro's pose. The Pinpoint
 * is never written during the game (writing it every frame erased motion and
 * made the heading drift): fused = rotate(oh) * pedroPose + (ox, oy).
 */
public class HiveLocalizer {

    /** What the B snap did this loop, so the OpMode can rumble. */
    public enum SnapEvent { NONE, SNAPPED_FULL, SNAPPED_XY_ONLY, FAILED }

    private final Follower follower;

    private double ox = 0, oy = 0, oh = 0;

    // Fusion state
    private boolean locked = false;
    private long lastFrameId = -1;
    private int rejectStreak = 0;
    private final ArrayDeque<double[]> initEstimates = new ArrayDeque<>();
    // {timeNanos, x, y, heading} of recent fused poses, for latency compensation
    private final ArrayDeque<double[]> poseHistory = new ArrayDeque<>();

    // B snap state
    private boolean snapping = false;
    private long snapStartNanos = 0;
    private final ArrayList<double[]> snapSamples = new ArrayList<>();
    private final ArrayList<Double> snapHeadings = new ArrayList<>();
    private SnapEvent snapEvent = SnapEvent.NONE;

    // Telemetry
    private String state = "searching";
    private double lastEstX, lastEstY, lastEstErr;
    private boolean correctedThisLoop = false;

    public HiveLocalizer(Follower follower) {
        this.follower = follower;
        // Default frame; the autonomous switches it after creating the localizer
        HiveField.setPedroIsField(false);
    }

    /** Set the start pose (one Pinpoint write while the robot is still) and clear corrections. */
    public void reset(Pose start) {
        follower.setPose(start);
        ox = 0;
        oy = 0;
        oh = 0;
        locked = false;
        rejectStreak = 0;
        initEstimates.clear();
        poseHistory.clear();
        snapping = false;
        state = "searching";
    }

    /** Field pose: Pedro/Pinpoint with the camera correction applied. */
    public Pose getPose() {
        Pose r = follower.pose();
        double c = Math.cos(oh), s = Math.sin(oh);
        return new Pose(c * r.x() - s * r.y() + ox, s * r.x() + c * r.y() + oy,
                AprilTagSystem.wrap(r.heading() + oh));
    }

    /** Convert a field heading into Pedro's raw heading (for headingLock). */
    public double toPedroHeading(double fieldHeading) {
        return AprilTagSystem.wrap(fieldHeading - oh);
    }

    public boolean isLocked() {
        return locked;
    }

    /**
     * Call once per loop BEFORE driving.
     * @param target   our CELL as seen by the camera, or null
     * @param cellX    that CELL's field x
     * @param cellY    that CELL's field y
     * @param snapPressed B was just pressed
     */
    public void update(HiveTarget target, double cellX, double cellY, boolean snapPressed) {
        correctedThisLoop = false;
        snapEvent = SnapEvent.NONE;

        if (target != null) {
            Velocity v = follower.velocity();
            boolean steady = Math.abs(Math.toDegrees(v.omega)) <= AutoAimConfig.relocMaxTurnDegPerSec
                    && Math.hypot(v.vx, v.vy) <= AutoAimConfig.relocMaxSpeedInPerSec;

            // Each camera frame is used once (the loop runs faster than the camera)
            boolean newFrame = target.frameId != lastFrameId;
            lastFrameId = target.frameId;

            if (snapping) {
                if (newFrame) collectSnapFrame(cellX, cellY, target);
            } else if (AutoAimConfig.relocalize && newFrame && steady
                    && target.tagCount >= AutoAimConfig.relocMinTags
                    && target.distanceIn <= AutoAimConfig.relocMaxDistIn) {
                fuseCamera(cellX, cellY, target);
            }
        }

        if (snapPressed) {
            snapping = true;
            snapSamples.clear();
            snapHeadings.clear();
            snapStartNanos = System.nanoTime();
            state = "B: snapping...";
        }
        if (snapping && System.nanoTime() - snapStartNanos > 1_500_000_000L) {
            snapping = false;
            state = snapSamples.isEmpty() ? "B: no tag in view" : "B: too few frames";
            snapEvent = SnapEvent.FAILED;
        }
    }

    /** Call once per loop AFTER follower.update(). */
    public void recordPose() {
        Pose p = getPose();
        long t = System.nanoTime();
        poseHistory.addLast(new double[]{t, p.x(), p.y(), p.heading()});
        while (!poseHistory.isEmpty() && t - poseHistory.peekFirst()[0] > 500_000_000L) {
            poseHistory.removeFirst();
        }
    }

    // ---------- fusion ----------

    /**
     * A camera frame gives where the robot WAS when the image was taken;
     * compare to the pose at that same moment and nudge by a small part of
     * the difference. Outliers are rejected.
     */
    private void fuseCamera(double cellX, double cellY, HiveTarget target) {
        long captureNanos = System.nanoTime() - (long) (target.ageMs * 1e6);
        double[] then = poseAt(captureNanos);

        double[] est = robotFromCell(cellX, cellY, target, then[3]);
        double dx = est[0] - then[1], dy = est[1] - then[2];
        double err = Math.hypot(dx, dy);
        lastEstX = est[0];
        lastEstY = est[1];
        lastEstErr = err;

        if (!locked) {
            // Initial lock: wait for several frames that agree with each other
            initEstimates.addLast(new double[]{dx, dy});
            while (initEstimates.size() > AutoAimConfig.relocInitFrames) initEstimates.removeFirst();
            state = "searching " + initEstimates.size() + "/" + AutoAimConfig.relocInitFrames;
            if (initEstimates.size() < AutoAimConfig.relocInitFrames) return;

            double mx = 0, my = 0;
            for (double[] e : initEstimates) { mx += e[0]; my += e[1]; }
            mx /= initEstimates.size();
            my /= initEstimates.size();
            for (double[] e : initEstimates) {
                if (Math.hypot(e[0] - mx, e[1] - my) > AutoAimConfig.relocInitSpreadIn) return;
            }
            shift(mx, my);
            locked = true;
            rejectStreak = 0;
            initEstimates.clear();
            state = "locked";
            correctedThisLoop = true;
            return;
        }

        if (err > AutoAimConfig.relocGateIn) {
            rejectStreak++;
            state = "rejected (" + rejectStreak + ")";
            if (rejectStreak >= AutoAimConfig.relocResetFrames) {
                // Camera keeps disagreeing: odometry probably got knocked, re-lock
                locked = false;
                initEstimates.clear();
                state = "re-locking";
            }
            return;
        }
        rejectStreak = 0;

        // Trust more tags and closer targets a bit more
        double w = AutoAimConfig.relocGain
                * Math.min(1.0, target.tagCount / 2.0)
                * (target.distanceIn < 60 ? 1.0 : 0.6);
        shift(w * dx, w * dy);
        state = "locked";
        correctedThisLoop = true;
    }

    private void shift(double dx, double dy) {
        ox += dx;
        oy += dy;
        for (double[] s : poseHistory) {
            s[1] += dx;
            s[2] += dy;
        }
    }

    /** Pose closest to the given time (falls back to the current pose). */
    private double[] poseAt(long timeNanos) {
        double[] best = null;
        for (double[] s : poseHistory) {
            if (best == null || Math.abs(s[0] - timeNanos) < Math.abs(best[0] - timeNanos)) {
                best = s;
            }
        }
        if (best == null) {
            Pose p = getPose();
            return new double[]{System.nanoTime(), p.x(), p.y(), p.heading()};
        }
        return best;
    }

    /** Robot center on the field given the CELL's field position and a heading. */
    public static double[] robotFromCell(double cellX, double cellY, HiveTarget t, double heading) {
        double c = Math.cos(heading), s = Math.sin(heading);
        double fx = t.fwdIn * c - t.leftIn * s;
        double fy = t.fwdIn * s + t.leftIn * c;
        return new double[]{cellX - fx, cellY - fy};
    }

    // ---------- B snap: average frames, set x, y AND heading ----------

    private void collectSnapFrame(double cellX, double cellY, HiveTarget target) {
        snapHeadings.add(target.rowHeadingRad());
        snapSamples.add(new double[]{cellX, cellY, target.fwdIn, target.leftIn});
        state = "B: snapping " + snapSamples.size() + "/" + AutoAimConfig.snapFrames;
        if (snapSamples.size() < AutoAimConfig.snapFrames) return;

        // Heading: circular mean of the tag-row headings, else keep the current one
        double sx = 0, sy = 0;
        int hn = 0;
        for (Double h : snapHeadings) {
            if (h == null) continue;
            sx += Math.cos(h);
            sy += Math.sin(h);
            hn++;
        }
        boolean headingFromTags = hn >= Math.max(2, snapHeadings.size() / 2);
        double heading = headingFromTags ? Math.atan2(sy, sx) : getPose().heading();

        double mx = 0, my = 0;
        double c = Math.cos(heading), s = Math.sin(heading);
        for (double[] k : snapSamples) {
            mx += k[0] - (k[2] * c - k[3] * s);
            my += k[1] - (k[2] * s + k[3] * c);
        }
        mx /= snapSamples.size();
        my /= snapSamples.size();

        // Set the correction so the field pose = (mx, my, heading); Pinpoint untouched
        Pose raw = follower.pose();
        oh = AprilTagSystem.wrap(heading - raw.heading());
        double c2 = Math.cos(oh), s2 = Math.sin(oh);
        ox = mx - (c2 * raw.x() - s2 * raw.y());
        oy = my - (s2 * raw.x() + c2 * raw.y());

        poseHistory.clear();
        lastEstX = mx;
        lastEstY = my;
        lastEstErr = 0;
        locked = true;
        rejectStreak = 0;
        initEstimates.clear();
        snapping = false;
        state = headingFromTags ? "snapped x/y/heading (B)" : "snapped x/y (B), heading kept";
        correctedThisLoop = true;
        snapEvent = headingFromTags ? SnapEvent.SNAPPED_FULL : SnapEvent.SNAPPED_XY_ONLY;
    }

    // ---------- telemetry ----------

    public SnapEvent getSnapEvent() { return snapEvent; }
    public String getState() { return state; }
    public boolean correctedThisLoop() { return correctedThisLoop; }
    public double getLastEstX() { return lastEstX; }
    public double getLastEstY() { return lastEstY; }
    public double getLastEstErr() { return lastEstErr; }
    public double getOffsetX() { return ox; }
    public double getOffsetY() { return oy; }
    public double getOffsetHeading() { return oh; }
}
