package org.firstinspires.ftc.teamcode.RobotSystems;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Util.HiveColor;

/**
 * Where the HIVE CELLs are, in PEDRO coordinates (inches).
 *
 * The field model in AutoAimConfig (redHiveX, hivePivotY, ...) is in field
 * coordinates, measured from the red/audience corner. Pedro starts at
 * (startX, startY) while the robot center is at (startSpotFieldX, startSpotFieldY)
 * on the field, so: pedro = field - startSpot + start. (Start heading 90 deg
 * keeps the axes aligned; see AutoAimConfig.)
 */
public final class HiveField {

    private HiveField() {}

    public static double fieldToPedroX(double fieldX) {
        return fieldX - AutoAimConfig.startSpotFieldX + AutoAimConfig.startX;
    }

    public static double fieldToPedroY(double fieldY) {
        return fieldY - AutoAimConfig.startSpotFieldY + AutoAimConfig.startY;
    }

    public static double pedroToFieldX(double pedroX) {
        return pedroX + AutoAimConfig.startSpotFieldX - AutoAimConfig.startX;
    }

    public static double pedroToFieldY(double pedroY) {
        return pedroY + AutoAimConfig.startSpotFieldY - AutoAimConfig.startY;
    }

    public static double cellX(HiveColor color) {
        double fieldX = color == HiveColor.RED ? AutoAimConfig.redHiveX : AutoAimConfig.blueHiveX;
        return fieldToPedroX(fieldX);
    }

    public static double cellY(boolean audienceSide) {
        double low = AutoAimConfig.hivePivotY - AutoAimConfig.cellOffsetIn;
        double high = AutoAimConfig.hivePivotY + AutoAimConfig.cellOffsetIn;
        return fieldToPedroY((audienceSide == AutoAimConfig.audienceIsLowY) ? low : high);
    }

    /** Center of our HIVE (pivot), used before any CELL has been seen. */
    public static double pivotY() {
        return fieldToPedroY(AutoAimConfig.hivePivotY);
    }
}
