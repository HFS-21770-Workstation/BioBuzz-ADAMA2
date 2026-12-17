package org.firstinspires.ftc.teamcode.OpModes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Config.CameraCalibrationStore;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem;
import org.firstinspires.ftc.teamcode.RobotSystems.AutoAim;
import org.firstinspires.ftc.teamcode.RobotSystems.Comands;
import org.firstinspires.ftc.teamcode.RobotSystems.HiveField;
import org.firstinspires.ftc.teamcode.RobotSystems.HiveLocalizer;
import org.firstinspires.ftc.teamcode.RobotSystems.Intake;
import org.firstinspires.ftc.teamcode.RobotSystems.Shooter;
import org.firstinspires.ftc.teamcode.Util.FieldCentricDrive;
import org.firstinspires.ftc.teamcode.Util.FieldDrawer;
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * BLUE TeleOp, one driver (gamepad1).
 *
 *   Left stick - drive, right stick - turn
 *   Right bumper (hold)  - aim at the HIVE
 *   A (cross)            - intake on / off
 *   X (square)           - stopper open / close
 *   Y (triangle)         - shooter on / off (intake runs with it)
 *   B (circle, hold)     - reverse intake
 *   D-pad up / down      - shooter RPM +/-
 *   D-pad left / right   - aim a bit left / right, Back - reset the aim offset
 *   Left bumper          - which CELL: auto / audience / far
 *   Right trigger        - set the position from the camera (stand still)
 *   Right stick click    - field-centric on / off
 *   Left stick click     - the direction the robot faces now = forward
 * INIT: Share (Back) = forget the position saved by the autonomous.
 */
@TeleOp(name = "00 TeleOp Blue", group = "TeleOps")
public class TeleOpBlue extends OpMode {

    private final HiveColor alliance = HiveColor.BLUE;
    // Field direction that is "away from the driver"
    private final double driverForwardDeg = 270;

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem aprilTag;
    private HiveLocalizer localizer;
    private final AutoAim autoAim = new AutoAim();
    private final FieldCentricDrive fieldDrive = new FieldCentricDrive();
    private FieldDrawer fieldDrawer;

    private Comands commands;
    private Command collect, reverse, shoot, openStopper, aim;
    private boolean collectOn = false;
    private boolean stopperOpen = false;
    private boolean triggerWasDown = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        CameraCalibrationStore.load();
        aprilTag = new AprilTagSystem(hardwareMap);
        localizer = new HiveLocalizer(follower);
        fieldDrawer = new FieldDrawer();

        commands = new Comands(shooter, autoAim, intake, follower, localizer, aprilTag);
        collect = commands.collect();
        reverse = commands.reverseIntake();
        shoot = commands.shoot();
        openStopper = commands.openStopper();
        aim = commands.aim();
    }

    @Override
    public void init_loop() {
        if (gamepad1.back) PoseStorage.fieldPose = null;
        telemetry.addData("Start position", PoseStorage.fieldPose == null
                ? "default (field center)" : "from the last run (Share = forget)");
        telemetry.update();
    }

    @Override
    public void start() {
        // Where the autonomous left the robot, or the default start spot
        Pose startPose;
        if (PoseStorage.fieldPose != null) {
            startPose = new Pose(HiveField.fieldToPedroX(PoseStorage.fieldPose.x()),
                    HiveField.fieldToPedroY(PoseStorage.fieldPose.y()),
                    PoseStorage.fieldPose.heading());
        } else {
            startPose = new Pose(AutoAimConfig.startX, AutoAimConfig.startY,
                    Math.toRadians(AutoAimConfig.startHeadingDeg));
        }
        commands.start(alliance, startPose);
        fieldDrive.setForwardHeading(Math.toRadians(driverForwardDeg));
    }

    @Override
    public void loop() {
        // ---------- Drive ----------
        DrivePowers drive = fieldDrive.drive(-gamepad1.left_stick_x, gamepad1.left_stick_y,
                gamepad1.right_stick_x, localizer.getPose().heading(), 1.0);
        commands.setSticks(drive.forward(), drive.strafe());

        // ---------- Buttons ----------
        if (gamepad1.rightBumperWasPressed()) aim.schedule();
        if (gamepad1.rightBumperWasReleased()) aim.cancel();
        // While aiming, the aim command drives
        if (!aim.isScheduled()) follower.manual(drive.forward(), drive.strafe(), drive.turn());

        if (gamepad1.yWasPressed()) {
            if (shoot.isScheduled()) shoot.cancel();
            else shoot.schedule();
        }
        if (gamepad1.aWasPressed()) {
            collectOn = !collectOn;
            if (!collectOn) collect.cancel();
        }
        if (gamepad1.bWasPressed()) reverse.schedule();
        if (gamepad1.bWasReleased()) reverse.cancel();
        if (gamepad1.xWasPressed()) {
            stopperOpen = !stopperOpen;
            if (stopperOpen) openStopper.schedule();
        }
        // Intake when not shooting or reversing (those commands run it themselves)
        if (!shoot.isScheduled() && !reverse.isScheduled()) {
            if (collectOn && !stopperOpen) {
                if (!collect.isScheduled()) collect.schedule(); // also closes the stopper
            } else if (collectOn) {
                intake.startIntake(); // stopper open: collect() would close it
            } else {
                intake.stopIntake();
            }
        }

        if (gamepad1.dpadUpWasPressed()) commands.changeRPM(AutoAimConfig.rpmStep);
        if (gamepad1.dpadDownWasPressed()) commands.changeRPM(-AutoAimConfig.rpmStep);
        if (gamepad1.dpadLeftWasPressed()) commands.changeAim(AutoAimConfig.aimOffsetStepDeg);
        if (gamepad1.dpadRightWasPressed()) commands.changeAim(-AutoAimConfig.aimOffsetStepDeg);
        if (gamepad1.back) commands.resetAim();
        if (gamepad1.leftBumperWasPressed()) commands.cycleCell();
        boolean triggerDown = gamepad1.right_trigger > 0.5;
        if (triggerDown && !triggerWasDown) commands.snapPosition();
        triggerWasDown = triggerDown;
        if (gamepad1.rightStickButtonWasPressed()) fieldDrive.toggle();
        if (gamepad1.leftStickButtonWasPressed()) {
            fieldDrive.setForwardHeading(localizer.getPose().heading());
        }

        commands.update();
        if (stopperOpen) intake.stopperOpen();
        else intake.stopperClose();

        // ---------- Save the position + telemetry ----------
        Pose pose = localizer.getPose();
        PoseStorage.fieldPose = new Pose(HiveField.pedroToFieldX(pose.x()),
                HiveField.pedroToFieldY(pose.y()), pose.heading());

        telemetry.addData("Shooter", shoot.isScheduled() ? "ON" : "off");
        telemetry.addData("RPM", "%.0f / %.0f (%+.0f)", shooter.getVelocityLeft(),
                commands.getTargetRPM(), commands.getRpmOffset());
        telemetry.addData("At speed", commands.isAtSpeed());
        telemetry.addData("Aim", aim.isScheduled() ? autoAim.getSource() : "off");
        telemetry.addData("Aim offset deg", commands.getAimOffsetDeg());
        telemetry.addData("Intake", collectOn);
        telemetry.addData("Stopper", stopperOpen ? "OPEN" : "closed");
        telemetry.addData("Cell", commands.getCellChoice());
        telemetry.addData("Drive", fieldDrive.isEnabled() ? "FIELD centric" : "ROBOT centric");
        telemetry.addData("Field x / y", "%.1f / %.1f", PoseStorage.fieldPose.x(), PoseStorage.fieldPose.y());
        telemetry.update();
        fieldDrawer.draw(pose, alliance, autoAim);
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (shooter != null) shooter.stopShooter();
        if (intake != null) intake.stopIntake();
        if (aprilTag != null) aprilTag.stop();
    }
}
