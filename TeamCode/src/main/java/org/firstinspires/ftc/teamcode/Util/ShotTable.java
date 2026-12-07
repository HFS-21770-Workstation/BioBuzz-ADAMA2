package org.firstinspires.ftc.teamcode.Util;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;

/**
 * Shooter RPM for a distance to the CELL (inches), using the calculateShootPower
 * polynomial through the 4 points in AutoAimConfig.
 *
 * Use only a few smoothed points: the polynomial passes exactly through every
 * sample, so all 8 raw measurements would swing to absurd values between them.
 * Outside the measured range the distance is clamped to the first/last point.
 */
public final class ShotTable {

    private ShotTable() {}

    private static calculateShootPower curve;
    private static String curveKey = "";

    public static double rpmFor(double distanceIn) {
        double[] d = {AutoAimConfig.shotDist1, AutoAimConfig.shotDist2,
                AutoAimConfig.shotDist3, AutoAimConfig.shotDist4};
        double[] r = {AutoAimConfig.shotRpm1, AutoAimConfig.shotRpm2,
                AutoAimConfig.shotRpm3, AutoAimConfig.shotRpm4};

        // Rebuild only when the points change (e.g. edited in Panels)
        String key = java.util.Arrays.toString(d) + java.util.Arrays.toString(r);
        if (!key.equals(curveKey)) {
            calculateShootPower.Builder builder = new calculateShootPower.Builder();
            for (int i = 0; i < d.length; i++) builder.addSample(d[i], r[i]);
            curve = builder.build();
            curveKey = key;
        }

        double clamped = Math.max(d[0], Math.min(d[d.length - 1], distanceIn));
        double rpm = curve.calculateVelocity(clamped);
        // Safety net against a bad set of points
        return Math.max(AutoAimConfig.shotMinRPM, Math.min(AutoAimConfig.shotMaxRPM, rpm));
    }
}
