package org.firstinspires.ftc.teamcode.OpModes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Config.CameraCalibrationStore;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.HiveTarget;
import org.firstinspires.ftc.teamcode.Util.HiveColor;

/**
 * Robot does not drive. Shows what the Limelight measures in the ROBOT frame
 * so the camera mount and the field model can be tuned live in Panels.
 *
 * 1. Pitch: drive/push the robot closer and farther. "U" (height) of a cluster
 *    must stay constant. If it grows when closer/farther, fix camPitchDeg.
 * 2. Side offset: put the robot center straight under/in front of a CELL.
 *    "L" must be ~0. If not, fix camLeftIn (and camYawDeg if it changes with distance).
 * 3. Distance: measure robot center -> CELL with a tape. Compare to "dist".
 *    If off, check the tag size in the Limelight pipeline, then camForwardIn.
 * 4. Field model: place the robot at a measured pose (calibX/Y/HeadingDeg).
 *    "field x/y" is where that CELL is in Pedro coordinates: copy into
 *    redHiveX / blueHiveX / hivePivotY / cellOffsetIn.
 * 5. Heading: "row heading" should equal calibHeadingDeg. If it's off by a
 *    constant, set tagHeadingOffsetDeg.
 */
@TeleOp(name = "Limelight Calibration")
public class LimelightCalibration extends OpMode {

    private AprilTagSystem aprilTag;
    private boolean calibLoaded = false;
    private TelemetryManager panels;

    @Override
    public void init() {
        calibLoaded = CameraCalibrationStore.load();
        aprilTag = new AprilTagSystem(hardwareMap);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    @Override
    public void loop() {
        aprilTag.update();

        double h = Math.toRadians(AutoAimConfig.calibHeadingDeg);
        double c = Math.cos(h), s = Math.sin(h);

        panels.addData("Camera calibration", calibLoaded ? "loaded from robot" : "using Panels values");
        panels.addData("Calib pose", String.format("%.1f, %.1f, %.0f deg",
                AutoAimConfig.calibX, AutoAimConfig.calibY, AutoAimConfig.calibHeadingDeg));

        int shown = 0;
        for (HiveColor color : HiveColor.values()) {
            for (boolean audience : new boolean[]{true, false}) {
                HiveTarget t = aprilTag.getCluster(color, audience);
                if (t == null) continue;
                shown++;

                String name = color + (audience ? " audience" : " far");
                double fieldX = AutoAimConfig.calibX + t.fwdIn * c - t.leftIn * s;
                double fieldY = AutoAimConfig.calibY + t.fwdIn * s + t.leftIn * c;
                Double rowH = t.rowHeadingRad();

                StringBuilder ids = new StringBuilder();
                for (int id : t.ids) ids.append(id).append(' ');

                panels.addData(name + " tags", ids.toString().trim());
                panels.addData(name + " F/L/U in", String.format("%.1f, %.1f, %.1f",
                        t.fwdIn, t.leftIn, t.upIn));
                panels.addData(name + " dist in / bearing", String.format("%.1f / %.1f deg",
                        t.distanceIn, t.bearingDeg));
                panels.addData(name + " field x/y", String.format("%.1f, %.1f", fieldX, fieldY));
                panels.addData(name + " offset from pivot y", String.format("%.1f",
                        Math.abs(fieldY - AutoAimConfig.hivePivotY)));
                panels.addData(name + " row heading", rowH == null ? "need 2+ tags"
                        : String.format("%.1f deg", Math.toDegrees(rowH)));
            }
        }

        if (shown == 0) {
            panels.addLine("No HIVE tags in view");
        }

        panels.update(telemetry);
    }

    @Override
    public void stop() {
        if (aprilTag != null) aprilTag.stop();
    }
}
