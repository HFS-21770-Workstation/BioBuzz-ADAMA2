package org.firstinspires.ftc.teamcode.OpModes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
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
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Find the right shooter RPM for each distance.
 *
 * Drive to a spot, hold RB to aim, change the RPM until shots go in, then
 * press Left bumper: the distance to the CELL and the RPM are saved.
 * Repeat at several distances. The table is shown on screen and saved to
 * FIRST/shot_table.csv on the robot (kept between runs).
 *
 * Controls (gamepad1):
 *   Left stick / right stick - drive (field-centric) / turn,  RB (hold) - auto-aim
 *   D-pad up/down - RPM +/- 100,  right/left trigger - RPM +/- 25
 *   D-pad left/right - move the aim left / right,  right stick click - reset aim
 *   Y - shooter on/off,  A - intake on/off,  X - stopper
 *   Left bumper - SAVE this distance + RPM,  Back - delete last saved
 *   Circle (hold) - reverse intake
 *   Left stick click - hold still: set position from the camera
 * Init: D-pad left = RED, right = BLUE.
 */
@Configurable
@TeleOp(name = "Shot Tuning (RPM vs distance)")
public class ShotTuning extends OpMode {

    public static double startRPM = 1300;
    public static double bigStep = 100;
    public static double smallStep = 25;
    public static double aimStepDeg = 2;

    private static final File FILE = new File(AppUtil.FIRST_FOLDER, "shot_table.csv");

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem aprilTag;
    private HiveLocalizer localizer;
    private final AutoAim autoAim = new AutoAim();
    private FieldDrawer fieldDrawer;
    private final FieldCentricDrive fieldDrive = new FieldCentricDrive();
    private TelemetryManager panels;

    private HiveColor alliance = HiveColor.RED;
    private double rpm;
    private boolean isShooter = false, isIntake = false, isStopperOpen = false;
    private boolean wasAtSpeed = false;
    private double aimDeltaDeg = 0; // + = shot goes left
    private String lastAction = "";

    /** {distanceIn, rpm} */
    private final List<double[]> table = new ArrayList<>();

    private final Gamepad previous = new Gamepad();

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        CameraCalibrationStore.load();
        aprilTag = new AprilTagSystem(hardwareMap);
        localizer = new HiveLocalizer(follower);
        fieldDrawer = new FieldDrawer();
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        rpm = startRPM;
        loadTable();
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) alliance = HiveColor.RED;
        if (gamepad1.dpad_right) alliance = HiveColor.BLUE;
        telemetry.addLine("D-pad left = RED, right = BLUE");
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Saved points from before", table.size());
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

        // ---------- vision + position ----------
        aprilTag.update();
        HiveTarget target = aprilTag.getCell(alliance, CellChoice.AUTO);
        double cellY = target != null ? HiveField.cellY(target.audienceSide) : 0;
        localizer.update(target, HiveField.cellX(alliance), cellY, gp.left_stick_button && !previous.left_stick_button);
        Pose pose = localizer.getPose();
        // D-pad sides: move the aim a few degrees
        if (gp.dpad_left && !previous.dpad_left) {
            aimDeltaDeg += aimStepDeg;
            gamepad1.rumble(0.3, 0.3, 80);
        }
        if (gp.dpad_right && !previous.dpad_right) {
            aimDeltaDeg -= aimStepDeg;
            gamepad1.rumble(0.3, 0.3, 80);
        }
        if (gp.right_stick_button && !previous.right_stick_button) {
            aimDeltaDeg = 0;
            gamepad1.rumbleBlips(2);
        }
        double aimOffsetDeg = AutoAimConfig.txOffsetDeg + aimDeltaDeg;
        autoAim.update(target, alliance, pose, localizer.isLocked(), aimOffsetDeg,
                follower.velocity().omega);

        // ---------- drive (RB = auto-aim) ----------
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

        // ---------- distance to the CELL ----------
        double distanceIn;
        String distanceFrom;
        if (target != null) {
            distanceIn = target.distanceIn;
            distanceFrom = "camera";
        } else {
            distanceIn = Math.hypot(autoAim.getAimX() - pose.x(), autoAim.getAimY() - pose.y());
            distanceFrom = autoAim.hasSeenCell() ? "odometry" : "unknown (no tag seen yet)";
        }
        boolean distanceValid = target != null || autoAim.hasSeenCell();

        // ---------- buttons ----------
        if (gp.dpad_up && !previous.dpad_up) rpm += bigStep;
        if (gp.dpad_down && !previous.dpad_down) rpm -= bigStep;
        if (gp.right_trigger > 0.5 && previous.right_trigger <= 0.5) rpm += smallStep;
        if (gp.left_trigger > 0.5 && previous.left_trigger <= 0.5) rpm -= smallStep;
        rpm = Math.max(0, rpm);

        if (gp.y && !previous.y) isShooter = !isShooter;
        if (gp.a && !previous.a) isIntake = !isIntake;
        // Holding circle (B) reverses the intake
        if (gp.b) intake.reversIntake();
        else if (isIntake) intake.startIntake();
        else intake.stopIntake();
        if (gp.x && !previous.x) {
            isStopperOpen = !isStopperOpen;
            if (isStopperOpen) intake.stopperOpen(); else intake.stopperClose();
        }

        if (gp.left_bumper && !previous.left_bumper) {
            if (distanceValid) {
                table.add(new double[]{distanceIn, rpm});
                saveTable();
                lastAction = String.format(Locale.US, "SAVED  %.1f in  ->  %.0f RPM", distanceIn, rpm);
                gamepad1.rumbleBlips(1);
            } else {
                lastAction = "Not saved: no distance yet (look at a CELL)";
                gamepad1.rumble(0.3, 0.3, 400);
            }
        }
        if (gp.back && !previous.back && !table.isEmpty()) {
            double[] removed = table.remove(table.size() - 1);
            saveTable();
            lastAction = String.format(Locale.US, "Deleted  %.1f in / %.0f RPM", removed[0], removed[1]);
            gamepad1.rumbleBlips(2);
        }

        // ---------- shooter ----------
        if (isShooter) shooter.setRPM(rpm); else shooter.stopShooter();
        boolean atSpeed = isShooter && shooter.isAtSpeed(rpm, AutoAimConfig.rpmTolerancePercent);
        if (atSpeed && !wasAtSpeed) gamepad1.rumble(0.4, 0.4, 300);
        wasAtSpeed = atSpeed;

        // ---------- screen ----------
        panels.addData("DISTANCE", distanceValid
                ? String.format(Locale.US, "%.1f in  (%.0f cm)  from %s", distanceIn, distanceIn * 2.54, distanceFrom)
                : distanceFrom);
        panels.addData("RPM (target)", String.format(Locale.US, "%.0f", rpm));
        panels.addData("RPM left / right", String.format(Locale.US, "%.0f / %.0f",
                shooter.getVelocityLeft(), shooter.getVelocityRight()));
        panels.addData("Shooter", isShooter ? (atSpeed ? "ON - at speed" : "ON - spinning up") : "OFF");
        panels.addData("Aim offset deg", String.format(Locale.US, "%.1f (+ = left)", aimOffsetDeg));
        panels.addData("Aimed", autoAim.isOnTarget(pose));
        panels.addData("Loc state", localizer.getState());
        if (!lastAction.isEmpty()) panels.addData("Last", lastAction);

        panels.addLine("---- saved table (" + table.size() + ") ----");
        List<double[]> sorted = new ArrayList<>(table);
        sorted.sort((p, q) -> Double.compare(p[0], q[0]));
        for (double[] row : sorted) {
            panels.addLine(String.format(Locale.US, "%6.1f in (%4.0f cm)  ->  %5.0f RPM",
                    row[0], row[0] * 2.54, row[1]));
        }
        panels.update(telemetry);

        fieldDrawer.draw(pose, alliance, autoAim);
        previous.copy(gp);
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stopShooter();
        if (intake != null) intake.stopIntake();
        if (aprilTag != null) aprilTag.stop();
    }

    // ---------- file ----------

    private void saveTable() {
        StringBuilder sb = new StringBuilder("distance_in,distance_cm,rpm\n");
        for (double[] row : table) {
            sb.append(String.format(Locale.US, "%.2f,%.1f,%.0f%n", row[0], row[0] * 2.54, row[1]));
        }
        ReadWriteFile.writeFile(FILE, sb.toString());
    }

    private void loadTable() {
        table.clear();
        if (!FILE.exists()) return;
        try {
            for (String line : ReadWriteFile.readFile(FILE).split("\n")) {
                String[] parts = line.trim().split(",");
                if (parts.length < 3 || parts[0].startsWith("distance")) continue;
                table.add(new double[]{Double.parseDouble(parts[0]), Double.parseDouble(parts[2])});
            }
        } catch (RuntimeException e) {
            table.clear();
        }
    }
}
