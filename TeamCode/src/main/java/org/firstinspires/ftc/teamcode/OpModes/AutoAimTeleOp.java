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
import org.firstinspires.ftc.teamcode.Util.FieldDrawer;
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.Util.ShotDistance;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Controls (gamepad1):
 *   Right bumper (hold) - auto-aim the shooter at our HIVE's upward CELL
 *   D-pad left/right - aim a bit more left / right, Back - reset aim offset
 *   D-pad up/down - shooter +100 / -100 RPM
 *   Left bumper - cycle CELL lock: auto / audience / far
 *   A - intake on/off, X - stopper, Y - shooter on/off (intake runs with it)
 *   Right stick click - field-centric on/off, Left stick click - current direction = forward
 *   Circle (hold) - reverse intake
 *   Right trigger - hold still: average camera frames, set x, y and heading
 * Init: D-pad left = RED, right = BLUE.
 */
@TeleOp(name = "BioBuzz TeleOp (Auto-Aim)")
public class AutoAimTeleOp extends OpMode {

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem aprilTag;
    private HiveLocalizer localizer;
    private final AutoAim autoAim = new AutoAim();
    private final FieldCentricDrive fieldDrive = new FieldCentricDrive();
    private FieldDrawer fieldDrawer;
    private TelemetryManager panelsTelemetry;
    private boolean calibLoaded = false;

    private HiveColor alliance = HiveColor.RED;
    private CellChoice cellChoice = CellChoice.AUTO;

    // D-pad changes, added on top of the Panels values (so both work live)
    private double rpmDelta = 0;
    private final ShotDistance shotDistance = new ShotDistance();
    private double aimDeltaDeg = 0;

    private boolean isIntake = false;
    private boolean isStopperOpen = false;
    private boolean isShooter = false;
    private boolean wasAimed = false;
    private boolean wasAtSpeed = false;

    private final Gamepad previous = new Gamepad();

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        calibLoaded = CameraCalibrationStore.load();
        aprilTag = new AprilTagSystem(hardwareMap);
        localizer = new HiveLocalizer(follower);
        fieldDrawer = new FieldDrawer();
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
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
        localizer.reset(new Pose(
                AutoAimConfig.startX,
                AutoAimConfig.startY,
                Math.toRadians(AutoAimConfig.startHeadingDeg)));
        autoAim.reset(alliance);
        fieldDrive.setForwardHeading(Math.toRadians(AutoAimConfig.startHeadingDeg));
    }

    @Override
    public void loop() {
        Gamepad gp = PanelsGamepad.INSTANCE
                .getFirstManager()
                .asCombinedFTCGamepad(gamepad1);

        handleButtons(gp);

        // ---------- Vision + localization ----------
        aprilTag.update();
        HiveTarget target = aprilTag.getCell(alliance, cellChoice);

        double cellX = HiveField.cellX(alliance);
        double cellY = target != null ? HiveField.cellY(target.audienceSide) : 0;
        localizer.update(target, cellX, cellY, gp.right_trigger > 0.5 && previous.right_trigger <= 0.5);
        rumbleForSnap(localizer.getSnapEvent());
        if (localizer.getSnapEvent() == HiveLocalizer.SnapEvent.SNAPPED_FULL
                || localizer.getSnapEvent() == HiveLocalizer.SnapEvent.SNAPPED_XY_ONLY) {
            autoAim.clearCameraCorrection();
        }

        Pose pose = localizer.getPose();

        // ---------- Aim + drive ----------
        double aimOffsetDeg = AutoAimConfig.txOffsetDeg + aimDeltaDeg;
        autoAim.update(target, alliance, pose, localizer.isLocked(), aimOffsetDeg,
                follower.velocity().omega);

        boolean aiming = gp.right_bumper;
        // Left stick axes are swapped on purpose: X drives what Y did, and Y what X did
        DrivePowers drive = fieldDrive.drive(-gp.left_stick_x, gp.left_stick_y, gp.right_stick_x,
                pose.heading(), 1.0);
        double forward = drive.forward();
        double strafe = drive.strafe();
        Double aimTurn = autoAim.turn(aiming, follower, localizer, pose, forward, strafe);
        follower.manual(forward, strafe, aimTurn != null ? aimTurn : drive.turn());

        follower.update();
        localizer.recordPose();
        pose = localizer.getPose();

        // ---------- Shooter ----------
        Double shotDistanceIn = shotDistance.update(target, autoAim, pose);
        double baseRPM = AutoAimConfig.rpmByDistance && shotDistanceIn != null
                ? Shooter.rpmForDistance(shotDistanceIn)
                : AutoAimConfig.shooterRPM;
        double targetRPM = Math.max(0, baseRPM + rpmDelta);
        if (isShooter) {
            shooter.setRPM(targetRPM);
        } else {
            shooter.stopShooter();
        }

        // Intake: on with A, and always on while the shooter is on
        // Holding circle (B) reverses the intake, whatever else is on
        if (gp.b) intake.reversIntake();
        else if (isIntake || isShooter) intake.startIntake();
        else intake.stopIntake();

        boolean atSpeed = isShooter && shooter.isAtSpeed(targetRPM, AutoAimConfig.rpmTolerancePercent);
        boolean aimed = aiming && autoAim.isOnTarget(pose) && atSpeed;

        // One long rumble when the shooter reaches speed, two blips when fully aimed
        if (atSpeed && !wasAtSpeed) {
            gamepad1.rumble(
                    AutoAimConfig.atSpeedRumblePower,
                    AutoAimConfig.atSpeedRumblePower,
                    AutoAimConfig.atSpeedRumbleMs);
        }
        if (aimed && !wasAimed) {
            gamepad1.rumbleBlips(2);
        }
        wasAtSpeed = atSpeed;
        wasAimed = aimed;

        addTelemetry(target, pose, aimOffsetDeg, targetRPM, atSpeed, aimed);
        fieldDrawer.draw(pose, alliance, autoAim);

        previous.copy(gp);
    }

    private void handleButtons(Gamepad gp) {
        if (gp.a && !previous.a) {
            isIntake = !isIntake;
        }
        if (gp.x && !previous.x) {
            isStopperOpen = !isStopperOpen;
            if (isStopperOpen) intake.stopperOpen(); else intake.stopperClose();
        }
        if (gp.y && !previous.y) {
            isShooter = !isShooter;
        }
        // D-pad left/right: nudge where the robot aims; Back: reset
        if (gp.dpad_left && !previous.dpad_left) {
            aimDeltaDeg += AutoAimConfig.aimOffsetStepDeg;
            gamepad1.rumble(0.3, 0.3, 80);
        }
        if (gp.dpad_right && !previous.dpad_right) {
            aimDeltaDeg -= AutoAimConfig.aimOffsetStepDeg;
            gamepad1.rumble(0.3, 0.3, 80);
        }
        if (gp.right_stick_button && !previous.right_stick_button) {
            fieldDrive.toggle();
            gamepad1.rumbleBlips(fieldDrive.isEnabled() ? 2 : 1);
        }
        if (gp.left_stick_button && !previous.left_stick_button) {
            fieldDrive.setForwardHeading(localizer.getPose().heading());
            gamepad1.rumbleBlips(1);
        }
        if (gp.back && !previous.back) {
            aimDeltaDeg = 0;
            gamepad1.rumbleBlips(2);
        }
        // D-pad up/down: shooter speed
        if (gp.dpad_up && !previous.dpad_up) {
            rpmDelta += AutoAimConfig.rpmStep;
            gamepad1.rumble(0.3, 0.3, 80);
        }
        if (gp.dpad_down && !previous.dpad_down) {
            rpmDelta -= AutoAimConfig.rpmStep;
            gamepad1.rumble(0.3, 0.3, 80);
        }
        // Left bumper: cycle which CELL to lock (auto / audience / far)
        if (gp.left_bumper && !previous.left_bumper) {
            cellChoice = cellChoice == CellChoice.AUTO ? CellChoice.AUDIENCE
                    : cellChoice == CellChoice.AUDIENCE ? CellChoice.FAR : CellChoice.AUTO;
        }
    }

    private void rumbleForSnap(HiveLocalizer.SnapEvent e) {
        switch (e) {
            case SNAPPED_FULL: gamepad1.rumbleBlips(1); break;
            case SNAPPED_XY_ONLY: gamepad1.rumbleBlips(3); break;
            case FAILED: gamepad1.rumble(0.3, 0.3, 400); break;
            default: break;
        }
    }

    private void addTelemetry(HiveTarget target, Pose pose, double aimOffsetDeg,
                              double targetRPM, boolean atSpeed, boolean aimed) {
        Double desired = autoAim.getDesiredHeading();
        Double tgt = autoAim.getTargetHeading();
        Double rowH = target == null ? null : target.rowHeadingRad();

        panelsTelemetry.addData("Camera calibration", calibLoaded ? "loaded from robot" : "using Panels values");
        panelsTelemetry.addData("Drive", fieldDrive.isEnabled() ? "FIELD centric" : "ROBOT centric");
        panelsTelemetry.addData("Alliance", alliance);
        panelsTelemetry.addData("Cell mode", cellChoice);
        panelsTelemetry.addData("Aim offset deg", String.format("%.1f (D-pad %+.1f)", aimOffsetDeg, aimDeltaDeg));
        panelsTelemetry.addData("RPM D-pad change", rpmDelta);
        panelsTelemetry.addData("Cell", target == null ? "none" : (target.audienceSide ? "audience" : "far"));
        panelsTelemetry.addData("Tags", target == null ? 0 : target.tagCount);
        panelsTelemetry.addData("Cell F/L/U in", target == null ? "-" : String.format("%.1f, %.1f, %.1f",
                target.fwdIn, target.leftIn, target.upIn));
        panelsTelemetry.addData("Distance in", target == null ? -1 : target.distanceIn);
        panelsTelemetry.addData("Tag-row heading deg", rowH == null ? "-" : String.format("%.1f", Math.toDegrees(rowH)));
        panelsTelemetry.addData("Aim source", autoAim.getSource());
        panelsTelemetry.addData("Camera aim correction deg", autoAim.getCameraCorrectionDeg());
        panelsTelemetry.addData("Robot x/y", String.format("%.1f, %.1f", pose.x(), pose.y()));
        panelsTelemetry.addData("Heading deg", Math.toDegrees(pose.heading()));
        panelsTelemetry.addData("Aim point x/y", String.format("%.1f, %.1f", autoAim.getAimX(), autoAim.getAimY()));
        panelsTelemetry.addData("Desired heading deg", desired == null ? "-" : String.format("%.1f", Math.toDegrees(desired)));
        panelsTelemetry.addData("Aim error deg", desired == null ? "-" : String.format("%.1f",
                Math.toDegrees(AprilTagSystem.wrap(desired - pose.heading()))));
        panelsTelemetry.addData("Aiming", tgt != null);
        panelsTelemetry.addData("Loc state", localizer.getState());
        panelsTelemetry.addData("Relocalized", localizer.correctedThisLoop());
        panelsTelemetry.addData("Camera est x/y", String.format("%.1f, %.1f",
                localizer.getLastEstX(), localizer.getLastEstY()));
        panelsTelemetry.addData("Camera vs odo in", localizer.getLastEstErr());
        panelsTelemetry.addData("Camera correction x/y/h", String.format("%.1f, %.1f, %.1f deg",
                localizer.getOffsetX(), localizer.getOffsetY(), Math.toDegrees(localizer.getOffsetHeading())));
        panelsTelemetry.addData("Shot distance in", shotDistance.get() == null ? "-"
                : String.format("%.1f", shotDistance.get()));
        panelsTelemetry.addData("Target RPM", targetRPM);
        panelsTelemetry.addData("Left RPM", shooter.getVelocityLeft());
        panelsTelemetry.addData("Right RPM", shooter.getVelocityRight());
        panelsTelemetry.addData("At speed", atSpeed);
        panelsTelemetry.addData("Shooter", isShooter);
        panelsTelemetry.addData("Intake", isIntake || isShooter);
        panelsTelemetry.addData("AIMED", aimed);
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stopShooter();
        if (intake != null) intake.stopIntake();
        if (aprilTag != null) aprilTag.stop();
    }
}
