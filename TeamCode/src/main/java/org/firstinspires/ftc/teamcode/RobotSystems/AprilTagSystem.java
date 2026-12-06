
package org.firstinspires.ftc.teamcode.RobotSystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Util.HiveColor;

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

    /** Averaged data for one CELL's 4-tag cluster. */
    public static class HiveTarget {
        public final double txDeg;
        public final double tyDeg;
        public final double distanceCm;
        public final boolean audienceSide;
        public final int tagCount;

        HiveTarget(double txDeg, double tyDeg, double distanceCm,
                   boolean audienceSide, int tagCount) {
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
            this.distanceCm = distanceCm;
            this.audienceSide = audienceSide;
            this.tagCount = tagCount;
        }
    }

    public HiveTarget getUpCell(HiveColor color) {
        return getCell(color, CellChoice.AUTO);
    }

    /**
     * Manual §9.9: red far 30-33, red audience 34-37,
     * blue audience 38-41, blue far 42-45.
     * AUTO picks the cluster with the larger ty: the upward-facing CELL
     * sits higher on the pivot (§9.6.2, Figure 9-10).
     */
    public HiveTarget getCell(HiveColor color, CellChoice choice) {

        LLResult result = latestResult;

        if (result == null || !result.isValid()) {
            return null;
        }

        int audienceFirst = (color == HiveColor.RED) ? 34 : 38;
        int farFirst = (color == HiveColor.RED) ? 30 : 42;

        HiveTarget audience = averageCluster(
                result.getFiducialResults(), audienceFirst, true);
        HiveTarget far = averageCluster(
                result.getFiducialResults(), farFirst, false);

        switch (choice) {
            case AUDIENCE:
                return audience;
            case FAR:
                return far;
            default:
                if (audience == null) return far;
                if (far == null) return audience;
                return (audience.tyDeg >= far.tyDeg) ? audience : far;
        }
    }

    private HiveTarget averageCluster(
            List<LLResultTypes.FiducialResult> tags,
            int firstId,
            boolean audienceSide) {

        double tx = 0, ty = 0, dist = 0;
        int count = 0;

        for (LLResultTypes.FiducialResult tag : tags) {

            int id = tag.getFiducialId();

            if (id < firstId || id > firstId + 3) {
                continue;
            }

            Position p = tag.getTargetPoseCameraSpace().getPosition();

            // Horizontal distance (camera x = sideways, z = forward), meters -> cm
            double horizontal = Math.hypot(p.x, p.z) * 100.0;

            tx += tag.getTargetXDegrees();
            ty += tag.getTargetYDegrees();
            dist += horizontal;
            count++;
        }

        if (count == 0) {
            return null;
        }

        return new HiveTarget(
                tx / count, ty / count, dist / count, audienceSide, count);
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
