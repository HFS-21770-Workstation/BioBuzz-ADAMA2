
package org.firstinspires.ftc.teamcode.RobotSystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Util.HiveColor;

import java.util.ArrayList;
import java.util.List;

public class AprilTagSystem {

    private Limelight3A limelight;
    private LLResult latestResult;

    private static final int[] RED_TAGS = {
            30, 31, 32, 33,
            34, 35, 36, 37
    };

    private static final int[] BLUE_TAGS = {
            38, 39, 40, 41,
            42, 43, 44, 45
    };

    public AprilTagSystem(HardwareMap hardwareMap) {

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        limelight.pipelineSwitch(0);
        limelight.start();
    }

    /**
     * Pulls the latest Limelight result. Call once per loop, before getDistance().
     */
    public void update() {
        latestResult = limelight.getLatestResult();
    }

    public double getDistance(HiveColor color) {

        LLResult result = latestResult;

        if (result == null || !result.isValid()) {
            return -1;
        }

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        double closestDistance = Double.MAX_VALUE;

        for (LLResultTypes.FiducialResult tag : tags) {

            int id = tag.getFiducialId();

            if (isCorrectColor(id, color)) {

                Position position = tag
                        .getTargetPoseCameraSpace()
                        .getPosition();

                double distance = position.z * 100.0;

                if (distance > 0 && distance < closestDistance) {
                    closestDistance = distance;
                }
            }
        }

        if (closestDistance == Double.MAX_VALUE) {
            return -1;
        }

        return closestDistance;
    }

    /** Which CELL of our HIVE to lock onto. AUTO = the upward-facing one. */
    public enum CellChoice { AUTO, AUDIENCE, FAR }

    /**
     * One CELL's 4-tag cluster, measured in the ROBOT frame
     * (origin = robot center on the floor, +F forward, +L left, +U up, inches).
     * The camera's position/tilt from AutoAimConfig is already applied.
     */
    public static class HiveTarget {
        public final HiveColor color;
        public final boolean audienceSide;
        public final int tagCount;

        /** Cluster center relative to robot center, inches. */
        public final double fwdIn, leftIn, upIn;
        /** Horizontal distance robot center -> cluster, inches. */
        public final double distanceIn;
        /** Same, cm (kept for the RPM table). */
        public final double distanceCm;
        /** Angle robot forward -> cluster, degrees, left = positive. */
        public final double bearingDeg;

        /** Per-tag data: ID and robot-frame F/L, ordered along field +x. */
        public final int[] ids;
        public final double[] tagF, tagL;

        /** Unique per camera frame (Control Hub receive time, ns). */
        public long frameId;
        /** How old the image is, ms (capture + processing + staleness). */
        public double ageMs;

        HiveTarget(HiveColor color, boolean audienceSide,
                   double fwdIn, double leftIn, double upIn,
                   int[] ids, double[] tagF, double[] tagL) {
            this.color = color;
            this.audienceSide = audienceSide;
            this.fwdIn = fwdIn;
            this.leftIn = leftIn;
            this.upIn = upIn;
            this.distanceIn = Math.hypot(fwdIn, leftIn);
            this.distanceCm = distanceIn * 2.54;
            this.bearingDeg = Math.toDegrees(Math.atan2(leftIn, fwdIn));
            this.ids = ids;
            this.tagF = tagF;
            this.tagL = tagL;
            this.tagCount = ids.length;
        }

        /**
         * Robot heading on the field from the direction of the tag row.
         * The 4 tags of a cluster lie in a row along field +x (Fig 9-17),
         * parallel to the HIVE pivot, so tipping doesn't change it.
         * Needs at least 2 tags. Returns null otherwise.
         */
        public Double rowHeadingRad() {
            if (tagCount < 2) return null;
            int last = tagCount - 1;
            double vF = tagF[last] - tagF[0];
            double vL = tagL[last] - tagL[0];
            if (Math.hypot(vF, vL) < 2.0) return null; // tags too close to trust
            double a = Math.atan2(vL, vF);
            return wrap(-a + Math.toRadians(AutoAimConfig.tagHeadingOffsetDeg));
        }
    }

    public HiveTarget getUpCell(HiveColor color) {
        return getCell(color, CellChoice.AUTO);
    }

    /**
     * Manual §9.9: red far 30-33, red audience 34-37,
     * blue audience 38-41, blue far 42-45.
     * AUTO picks the cluster that is physically higher (larger U):
     * the upward-facing CELL sits higher on the pivot (Figure 9-10).
     */
    public HiveTarget getCell(HiveColor color, CellChoice choice) {

        HiveTarget audience = getCluster(color, true);
        HiveTarget far = getCluster(color, false);

        switch (choice) {
            case AUDIENCE:
                return audience;
            case FAR:
                return far;
            default:
                if (audience == null) return far;
                if (far == null) return audience;
                return (audience.upIn >= far.upIn) ? audience : far;
        }
    }

    /** One specific cluster, or null if none of its tags are visible. */
    public HiveTarget getCluster(HiveColor color, boolean audienceSide) {

        LLResult result = latestResult;

        if (result == null || !result.isValid()) {
            return null;
        }

        int firstId;
        boolean idsIncreaseAlongX;
        if (color == HiveColor.RED) {
            firstId = audienceSide ? 34 : 30;
            idsIncreaseAlongX = audienceSide;       // 34->37, far: 33->30
        } else {
            firstId = audienceSide ? 38 : 42;
            idsIncreaseAlongX = audienceSide;       // 38->41, far: 45->42
        }

        List<double[]> found = new ArrayList<>(); // {orderIndex, id, F, L, U}
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id < firstId || id > firstId + 3) continue;

            double[] flu = cameraToRobot(tag.getTargetPoseCameraSpace().getPosition());
            int order = idsIncreaseAlongX ? id - firstId : firstId + 3 - id;
            found.add(new double[]{order, id, flu[0], flu[1], flu[2]});
        }

        if (found.isEmpty()) {
            return null;
        }

        found.sort((a, b) -> Double.compare(a[0], b[0]));

        int n = found.size();
        int[] ids = new int[n];
        double[] tf = new double[n], tl = new double[n];
        double f = 0, l = 0, u = 0;
        for (int i = 0; i < n; i++) {
            double[] t = found.get(i);
            ids[i] = (int) t[1];
            tf[i] = t[2];
            tl[i] = t[3];
            f += t[2];
            l += t[3];
            u += t[4];
        }

        HiveTarget target = new HiveTarget(color, audienceSide,
                f / n, l / n, u / n, ids, tf, tl);
        target.frameId = result.getControlHubTimeStampNanos();
        target.ageMs = result.getStaleness()
                + result.getCaptureLatency() + result.getTargetingLatency();
        return target;
    }

    /**
     * Limelight camera space (x right, y down, z out of the lens) ->
     * robot frame {F forward, L left, U up}, inches, using the camera
     * mount from AutoAimConfig.
     */
    public static double[] cameraToRobot(Position p) {
        double x = p.unit.toInches(p.x);
        double y = p.unit.toInches(p.y);
        double z = p.unit.toInches(p.z);
        if (AutoAimConfig.invertCamX) x = -x;

        double f = z, l = -x, u = -y;

        double pitch = Math.toRadians(AutoAimConfig.camPitchDeg);
        double f1 = f * Math.cos(pitch) - u * Math.sin(pitch);
        double u1 = f * Math.sin(pitch) + u * Math.cos(pitch);

        double yaw = Math.toRadians(AutoAimConfig.camYawDeg);
        double k = AutoAimConfig.camScale;
        double f2 = k * (f1 * Math.cos(yaw) - l * Math.sin(yaw));
        double l2 = k * (f1 * Math.sin(yaw) + l * Math.cos(yaw));

        return new double[]{
                f2 + AutoAimConfig.camForwardIn,
                l2 + AutoAimConfig.camLeftIn,
                k * u1 + AutoAimConfig.camUpIn
        };
    }

    /**
     * Raw camera-space center of one cluster, inches {x right, y down, z fwd, tagCount}
     * (invertCamX applied). Null if fewer than minTags of its tags are visible.
     * Used by the auto-calibration.
     */
    public double[] rawCluster(HiveColor color, boolean audienceSide, int minTags) {
        LLResult result = latestResult;
        if (result == null || !result.isValid()) return null;

        int firstId = (color == HiveColor.RED)
                ? (audienceSide ? 34 : 30)
                : (audienceSide ? 38 : 42);

        double x = 0, y = 0, z = 0;
        int n = 0;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id < firstId || id > firstId + 3) continue;
            Position p = tag.getTargetPoseCameraSpace().getPosition();
            x += p.unit.toInches(p.x);
            y += p.unit.toInches(p.y);
            z += p.unit.toInches(p.z);
            n++;
        }
        if (n < minTags) return null;
        x /= n;
        if (AutoAimConfig.invertCamX) x = -x;
        return new double[]{x, y / n, z / n, n};
    }

    /**
     * Raw camera-space position of each visible tag of one cluster, inches:
     * list of {id, x right, y down, z fwd} (invertCamX applied).
     */
    public List<double[]> rawTags(HiveColor color, boolean audienceSide) {
        List<double[]> out = new ArrayList<>();
        LLResult result = latestResult;
        if (result == null || !result.isValid()) return out;

        int firstId = (color == HiveColor.RED)
                ? (audienceSide ? 34 : 30)
                : (audienceSide ? 38 : 42);

        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id < firstId || id > firstId + 3) continue;
            Position p = tag.getTargetPoseCameraSpace().getPosition();
            double x = p.unit.toInches(p.x);
            if (AutoAimConfig.invertCamX) x = -x;
            out.add(new double[]{id, x, p.unit.toInches(p.y), p.unit.toInches(p.z)});
        }
        return out;
    }

    /** Unique id of the latest frame (Control Hub receive time, ns), or -1. */
    public long frameId() {
        return latestResult == null ? -1 : latestResult.getControlHubTimeStampNanos();
    }

    public static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }

    private boolean isCorrectColor(int id, HiveColor color) {

        int[] ids = (color == HiveColor.RED)
                ? RED_TAGS
                : BLUE_TAGS;

        for (int tagID : ids) {
            if (id == tagID) {
                return true;
            }
        }

        return false;
    }

    public void stop() {
        limelight.stop();
    }
}
