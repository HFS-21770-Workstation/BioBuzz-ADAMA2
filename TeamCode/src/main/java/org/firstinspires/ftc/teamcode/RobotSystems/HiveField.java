package org.firstinspires.ftc.teamcode.RobotSystems;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Util.HiveColor;

/** Where the HIVE CELLs are on the field (Pedro coordinates, inches). Values in AutoAimConfig. */
public final class HiveField {

    private HiveField() {}

    public static double cellX(HiveColor color) {
        return color == HiveColor.RED ? AutoAimConfig.redHiveX : AutoAimConfig.blueHiveX;
    }

    public static double cellY(boolean audienceSide) {
        double low = AutoAimConfig.hivePivotY - AutoAimConfig.cellOffsetIn;
        double high = AutoAimConfig.hivePivotY + AutoAimConfig.cellOffsetIn;
        return (audienceSide == AutoAimConfig.audienceIsLowY) ? low : high;
    }

    /** Center of our HIVE (pivot), used before any CELL has been seen. */
    public static double pivotY() {
        return AutoAimConfig.hivePivotY;
    }
}
