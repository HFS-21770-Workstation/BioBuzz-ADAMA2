package org.firstinspires.ftc.teamcode.OpModes;

import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Config.CameraCalibrationStore;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.CellChoice;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.HiveTarget;
import org.firstinspires.ftc.teamcode.RobotSystems.AutoAim;
import org.firstinspires.ftc.teamcode.RobotSystems.HiveField;
import org.firstinspires.ftc.teamcode.RobotSystems.HiveLocalizer;
import org.firstinspires.ftc.teamcode.RobotSystems.Intake;
import org.firstinspires.ftc.teamcode.RobotSystems.Shooter;
import org.firstinspires.ftc.teamcode.Util.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.Util.ShotDistance;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Checks the distance-based shooter: the RPM comes from Shooter.rpmForDistance, you shoot
 * and mark each shot, and the log shows where the measurements need fixing.
 *
 * Controls (gamepad1):
 *   Sticks - drive (field-centric),  RB (hold) - auto-aim
 *   Y - shooter on/off,  A - intake on/off,  X - stopper
 *   After each shot: D-pad up = went IN, down = SHORT, right = LONG
 *   Back - delete the last mark,  Circle (hold) - reverse intake
 *   Left stick click - set position from the camera
 * Init: D-pad left = RED, right = BLUE.
 */
@TeleOp(name = "Auto Shot Test")
public class AutoShotTest extends OpMode {

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem aprilTag;
    private HiveLocalizer localizer;
    private final AutoAim autoAim = new AutoAim();
    private final ShotDistance shotDistance = new ShotDistance();
    private TelemetryManager panels;
    private final FieldCentricDrive fieldDrive = new FieldCentricDrive();

    private HiveColor alliance = HiveColor.RED;
    private boolean isShooter = false, isIntake = false, isStopperOpen = false;
    private boolean wasReady = false;

    private final List<String> log = new ArrayList<>();
    private int in = 0, shortShots = 0, longShots = 0;
    private final List<Integer> marks = new ArrayList<>(); // 0 in, 1 short, 2 long

    private final Gamepad previous = new Gamepad();

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        CameraCalibrationStore.load();
        aprilTag = new AprilTagSystem(hardwareMap);
        localizer = new HiveLocalizer(follower);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) alliance = HiveColor.RED;
        if (gamepad1.dpad_right) alliance = HiveColor.BLUE;
        telemetry.addLine("D-pad left = RED, right = BLUE");
        telemetry.addData("Alliance", alliance);
        telemetry.update();
    }

    @Override
    public void start() {
        localizer.reset(new Pose(AutoAimConfig.startX, AutoAimConfig.startY,
                Math.toRadians(AutoAimConfig.startHeadingDeg)));
        autoAim.reset(alliance);
        fieldDrive.setForwardHeading(Math.toRadians(AutoAimConfig.startHeadingDeg));
    }

    @Override
    public void loop() {
        Gamepad gp = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);

        // Same vision / aim / drive code as the TeleOp
        aprilTag.update();
        HiveTarget target = aprilTag.getCell(alliance, CellChoice.AUTO);
        double cellY = target != null ? HiveField.cellY(target.audienceSide) : 0;
        localizer.update(target, HiveField.cellX(alliance), cellY, gp.left_stick_button && !previous.left_stick_button);
        Pose pose = localizer.getPose();
        autoAim.update(target, alliance, pose, localizer.isLocked(), AutoAimConfig.txOffsetDeg,
                follower.velocity().omega);

        // Same stick mapping as the TeleOp
        DrivePowers drive = fieldDrive.drive(-gp.left_stick_x, gp.left_stick_y, gp.right_stick_x,
                pose.heading(), 1.0);
        double forward = drive.forward();
        double strafe = drive.strafe();
        Double aimTurn = autoAim.turn(gp.right_bumper, follower, localizer, pose, forward, strafe);
        follower.manual(forward, strafe, aimTurn != null ? aimTurn : drive.turn());
        follower.update();
        localizer.recordPose();
        pose = localizer.getPose();

        // RPM from the distance table
        Double distance = shotDistance.update(target, autoAim, pose);
        double rpm = distance != null ? Shooter.rpmForDistance(distance) : AutoAimConfig.shooterRPM;

        if (gp.y && !previous.y) isShooter = !isShooter;
        if (gp.a && !previous.a) isIntake = !isIntake;
        // Holding circle (B) reverses the intake; the shooter keeps the intake on
        if (gp.b) intake.reversIntake();
        else if (isIntake || isShooter) intake.startIntake();
        else intake.stopIntake();
        if (gp.x && !previous.x) {
            isStopperOpen = !isStopperOpen;
            if (isStopperOpen) intake.stopperOpen(); else intake.stopperClose();
        }
        if (isShooter) shooter.setRPM(rpm); else shooter.stopShooter();

        boolean atSpeed = isShooter && shooter.isAtSpeed(rpm, AutoAimConfig.rpmTolerancePercent);
        boolean aimed = autoAim.isOnTarget(pose);
        boolean ready = atSpeed && aimed && distance != null;
        if (ready && !wasReady) gamepad1.rumbleBlips(2);
        wasReady = ready;

        // Mark the result of the last shot
        if (gp.dpad_up && !previous.dpad_up) mark(0, distance, rpm);
        if (gp.dpad_down && !previous.dpad_down) mark(1, distance, rpm);
        if (gp.dpad_right && !previous.dpad_right) mark(2, distance, rpm);
        if (gp.back && !previous.back && !log.isEmpty()) {
            log.remove(log.size() - 1);
            int m = marks.remove(marks.size() - 1);
            if (m == 0) in--; else if (m == 1) shortShots--; else longShots--;
        }

        panels.addData("READY TO SHOOT", ready ? "YES" : "no");
        panels.addData("Distance", distance == null ? "look at a CELL first"
                : String.format(Locale.US, "%.1f in (%.0f cm) from %s",
                distance, distance * 2.54, shotDistance.getSource()));
        panels.addData("RPM from polynomial", String.format(Locale.US, "%.0f", rpm));
        panels.addData("RPM left / right", String.format(Locale.US, "%.0f / %.0f",
                shooter.getVelocityLeft(), shooter.getVelocityRight()));
        panels.addData("At speed / aimed", atSpeed + " / " + aimed);
        panels.addData("IN / SHORT / LONG", in + " / " + shortShots + " / " + longShots);
        for (int i = Math.max(0, log.size() - 12); i < log.size(); i++) {
            panels.addLine(log.get(i));
        }
        panels.update(telemetry);

        previous.copy(gp);
    }

    private void mark(int result, Double distance, double rpm) {
        if (distance == null) {
            gamepad1.rumble(0.3, 0.3, 400);
            return;
        }
        if (result == 0) in++; else if (result == 1) shortShots++; else longShots++;
        marks.add(result);
        String name = result == 0 ? "IN" : result == 1 ? "SHORT (add RPM)" : "LONG (lower RPM)";
        log.add(String.format(Locale.US, "%d. %.1f in, %.0f RPM -> %s",
                log.size() + 1, distance, rpm, name));
        gamepad1.rumble(0.3, 0.3, 80);
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stopShooter();
        if (intake != null) intake.stopIntake();
        if (aprilTag != null) aprilTag.stop();
    }
}
