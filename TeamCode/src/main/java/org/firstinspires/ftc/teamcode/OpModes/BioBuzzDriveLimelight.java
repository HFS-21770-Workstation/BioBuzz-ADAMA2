
package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem;
import org.firstinspires.ftc.teamcode.Util.HiveColor;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.bylazar.gamepad.PanelsGamepad;


@TeleOp(name = "BioBuzz Drive + AprilTag")
public class BioBuzzDriveLimelight extends OpMode {

    private Follower follower;
    private AprilTagSystem aprilTag;

    private TelemetryManager panelsTelemetry;

    @Override
    public void init() {

        // Initialize PedroPathing
        follower = Constants.create(hardwareMap);

        // Initialize AprilTag System
        aprilTag = new AprilTagSystem(hardwareMap);

        // Initialize Panels
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetry.addLine("Drive + AprilTag Ready");
        telemetry.update();
    }

    @Override
    public void loop() {

        // =========================
        // MECANUM DRIVE
        // =========================

        // Combined Panels + Driver Hub Gamepad
        Gamepad combined = PanelsGamepad.INSTANCE
                .getFirstManager()
                .asCombinedFTCGamepad(gamepad1);


        // =====================================
        // PEDRO PATHING DRIVE
        // =====================================

// PedroPathing 3 - Mecanum TeleOp Drive

        follower.manual(
                -combined.left_stick_y,
                combined.left_stick_x,
                combined.right_stick_x
        );

        follower.update();

        // =========================
        // APRIL TAG DISTANCE
        // =========================

        aprilTag.update();

        double redDistance =
                aprilTag.getDistance(HiveColor.RED);

        double blueDistance =
                aprilTag.getDistance(HiveColor.BLUE);

        // Driver Hub
        telemetry.addData(
                "Red Hive Distance",
                redDistance == -1 ? "Not Found" :
                        String.format("%.1f cm", redDistance)
        );

        telemetry.addData(
                "Blue Hive Distance",
                blueDistance == -1 ? "Not Found" :
                        String.format("%.1f cm", blueDistance)
        );

        // Panels Dashboard
        panelsTelemetry.addData("Red Hive Distance", redDistance);
        panelsTelemetry.addData("Blue Hive Distance", blueDistance);

        telemetry.update();
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void stop() {

        if (aprilTag != null) {
            aprilTag.stop();
        }
    }
}
