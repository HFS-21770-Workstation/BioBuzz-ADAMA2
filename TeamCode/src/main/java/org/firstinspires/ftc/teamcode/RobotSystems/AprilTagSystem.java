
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
