package org.firstinspires.ftc.teamcode.OpModes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Util.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Field-centric drive test (drive only, no shooter / intake).
 *
 * Push the left stick away from you and the robot moves away from you, no
 * matter which way it is facing. At START, "away from you" = the direction
 * the robot is facing. Point the robot away from the driver before START.
 *
 * Controls (gamepad1):
 *   Left stick - move,  right stick - turn
 *   A - switch field-centric / robot-centric (to compare)
 *   Y - the direction the robot faces NOW becomes "forward"
 *
 * First check in ROBOT mode: stick right = robot goes right, right stick
 * right = robot turns right. If not, flip FieldCentricDrive flipStrafe / flipTurn in Panels.
 * Then check "Heading deg": turning the robot LEFT must make it go UP.
 */
@Configurable
@TeleOp(name = "Field Centric Test")
public class FieldCentricTest extends OpMode {

    public static double maxPower = 1.0;

    private Follower follower;
    private TelemetryManager panels;

    private final FieldCentricDrive fieldDrive = new FieldCentricDrive();

    private final Gamepad previous = new Gamepad();

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    @Override
    public void start() {
        // Start at (0, 0), same start pose as the TeleOp (0, 0, 90 deg)
        follower.setPose(new Pose(AutoAimConfig.startX, AutoAimConfig.startY,
                Math.toRadians(AutoAimConfig.startHeadingDeg)));
        fieldDrive.setForwardHeading(Math.toRadians(AutoAimConfig.startHeadingDeg));
    }

    @Override
    public void loop() {
        Gamepad gp = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);

        double heading = follower.pose().heading();

        if (gp.a && !previous.a) {
            fieldDrive.toggle();
            gamepad1.rumbleBlips(fieldDrive.isEnabled() ? 2 : 1);
        }
        if (gp.y && !previous.y) {
            fieldDrive.setForwardHeading(heading);
            gamepad1.rumbleBlips(1);
        }

        DrivePowers powers = fieldDrive.drive(-gp.left_stick_y, gp.left_stick_x, gp.right_stick_x,
                heading, maxPower);
        double forward = powers.forward();
        double strafe = powers.strafe();
        double turn = powers.turn();
        follower.manual(powers);
        follower.update();

        panels.addData("Mode", fieldDrive.isEnabled() ? "FIELD centric" : "ROBOT centric");
        panels.addData("Robot x / y", String.format("%.1f / %.1f",
                follower.pose().x(), follower.pose().y()));
        panels.addData("Heading deg", Math.toDegrees(follower.pose().heading()));
        panels.addData("Angle from forward deg", Math.toDegrees(Math.atan2(
                Math.sin(heading - fieldDrive.getForwardHeading()), Math.cos(heading - fieldDrive.getForwardHeading()))));
        panels.addData("Stick forward / left", String.format("%.2f / %.2f", forward, strafe));
        panels.addData("Robot forward / left", String.format("%.2f / %.2f",
                powers.forward(), powers.strafe()));
        panels.addData("Turn (+ = left)", turn);
        panels.update(telemetry);

        previous.copy(gp);
    }
}
