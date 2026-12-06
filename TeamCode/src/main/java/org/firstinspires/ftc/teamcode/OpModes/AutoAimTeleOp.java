package org.firstinspires.ftc.teamcode.OpModes;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Config.CameraCalibrationStore;
import org.firstinspires.ftc.teamcode.Config.ShooterConfig;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.CellChoice;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.HiveTarget;
import org.firstinspires.ftc.teamcode.RobotSystems.Intake;
import org.firstinspires.ftc.teamcode.RobotSystems.Shooter;
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Controls (gamepad1):
 *   Right bumper (hold) - auto-aim the shooter at our HIVE's upward CELL
 *   D-pad left/right - aim a bit more left / right, Back - reset aim offset
 *   D-pad up/down - shooter +100 / -100 RPM
 *   Left bumper - cycle CELL lock: auto / audience / far
 *   A - intake on/off, X - stopper, Y - shooter on/off
 *   B - hold still: average camera frames, set Pedro x, y and heading
 * Init: D-pad left = RED, right = BLUE.
 */
@TeleOp(name = "BioBuzz TeleOp (Auto-Aim)")
public class AutoAimTeleOp extends OpMode {

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem aprilTag;
    private boolean calibLoaded = false;
    private TelemetryManager panelsTelemetry;
    private FieldManager field;

    private HiveColor alliance = HiveColor.RED;
    private CellChoice cellChoice = CellChoice.AUTO;

    private final PIDController headingController =
            new PIDController(AutoAimConfig.headingKP, 0, AutoAimConfig.headingKD);
    private Double targetHeading = null; // radians, field frame

    // Field point we aim at when the camera can't see (inches, Pedro field coords)
    private double aimX, aimY;
    private boolean lastCellAudience = true;
    private boolean seenCell = false;
    private boolean relocalizedThisLoop = false;

    // ---------- Camera + odometry fusion state ----------
    private boolean locLocked = false;          // passed the initial lock
    private long lastFrameId = -1;
    private int rejectStreak = 0;
    private double lastEstX, lastEstY, lastEstErr;
    private String locState = "searching";
    private final java.util.ArrayDeque<double[]> initEstimates = new java.util.ArrayDeque<>();
    // {timeNanos, x, y, heading} of recent odometry poses, for latency compensation
    private final java.util.ArrayDeque<double[]> poseHistory = new java.util.ArrayDeque<>();
    private String aimSource = "-";
    private Double desiredHeading = null; // radians, where auto-aim wants to point

    // Shooter speed, changed live with D-pad up
    private double shooterRpm = AutoAimConfig.shooterRPM;
    // Aim offset set live with the D-pad (degrees, left = positive)
    private double aimOffsetDeg = AutoAimConfig.txOffsetDeg;

    private boolean isIntake = false;
    private boolean isStopper = false;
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
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        field = PanelsField.INSTANCE.getField();
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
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
        follower.setPose(new Pose(
                AutoAimConfig.startX,
                AutoAimConfig.startY,
                Math.toRadians(AutoAimConfig.startHeadingDeg)));
        // Until a CELL is seen, aim at our HIVE's pivot
        aimX = hiveX(alliance);
        aimY = AutoAimConfig.hivePivotY;
        locLocked = false;
        initEstimates.clear();
        poseHistory.clear();
    }

    /**
     * Pedro/Pinpoint stays the main pose source. A camera frame gives an
     * estimate of where the robot WAS when the image was taken; compare it to
     * the odometry pose at that same moment, and nudge the current pose by a
     * small part of the difference. Outliers are rejected.
     */
    private void fuseCamera(double cellX, double cellY, HiveTarget target) {
        long captureNanos = System.nanoTime() - (long) (target.ageMs * 1e6);
        double[] then = poseAt(captureNanos);

        // Robot position at capture time = CELL - (CELL vector in robot frame,
        // rotated into the field by the Pinpoint heading at that moment)
        double[] est = robotFromCell(cellX, cellY, target, then[3]);
        double estX = est[0], estY = est[1];
        double dx = estX - then[1], dy = estY - then[2];
        double err = Math.hypot(dx, dy);

        lastEstX = estX;
        lastEstY = estY;
        lastEstErr = err;

        Pose now = follower.pose();

        if (!locLocked) {
            // Initial lock: wait for several frames that agree with each other
            initEstimates.addLast(new double[]{dx, dy});
            while (initEstimates.size() > AutoAimConfig.relocInitFrames) initEstimates.removeFirst();
            locState = "searching " + initEstimates.size() + "/" + AutoAimConfig.relocInitFrames;
            if (initEstimates.size() < AutoAimConfig.relocInitFrames) return;

            double mx = 0, my = 0;
            for (double[] e : initEstimates) { mx += e[0]; my += e[1]; }
            mx /= initEstimates.size();
            my /= initEstimates.size();
            for (double[] e : initEstimates) {
                if (Math.hypot(e[0] - mx, e[1] - my) > AutoAimConfig.relocInitSpreadIn) return;
            }
            follower.setPose(new Pose(now.x() + mx, now.y() + my, now.heading()));
            shiftHistory(mx, my);
            locLocked = true;
            rejectStreak = 0;
            initEstimates.clear();
            locState = "locked";
            relocalizedThisLoop = true;
            return;
        }

        if (err > AutoAimConfig.relocGateIn) {
            rejectStreak++;
            locState = "rejected (" + rejectStreak + ")";
            if (rejectStreak >= AutoAimConfig.relocResetFrames) {
                // Camera keeps disagreeing: odometry probably got knocked, re-lock
                locLocked = false;
                initEstimates.clear();
                locState = "re-locking";
            }
            return;
        }
        rejectStreak = 0;

        // Trust more tags and closer targets a bit more
        double w = AutoAimConfig.relocGain
                * Math.min(1.0, target.tagCount / 2.0)
                * (target.distanceIn < 60 ? 1.0 : 0.6);
        follower.setPose(new Pose(now.x() + w * dx, now.y() + w * dy, now.heading()));
        shiftHistory(w * dx, w * dy);
        locState = "locked";
        relocalizedThisLoop = true;
    }

    private void recordPose() {
        Pose p = follower.pose();
        long t = System.nanoTime();
        poseHistory.addLast(new double[]{t, p.x(), p.y(), p.heading()});
        while (!poseHistory.isEmpty() && t - poseHistory.peekFirst()[0] > 500_000_000L) {
            poseHistory.removeFirst();
        }
    }

    /** Odometry pose closest to the given time (falls back to the current pose). */
    private double[] poseAt(long timeNanos) {
        double[] best = null;
        for (double[] s : poseHistory) {
            if (best == null || Math.abs(s[0] - timeNanos) < Math.abs(best[0] - timeNanos)) {
                best = s;
            }
        }
        if (best == null) {
            Pose p = follower.pose();
            return new double[]{System.nanoTime(), p.x(), p.y(), p.heading()};
        }
        return best;
    }

    /** Keep history consistent after moving the pose. */
    private void shiftHistory(double dx, double dy) {
        for (double[] s : poseHistory) {
            s[1] += dx;
            s[2] += dy;
        }
    }

    /** Robot center on the field given the CELL's field position and a heading. */
    private static double[] robotFromCell(double cellX, double cellY,
                                          HiveTarget t, double heading) {
        double c = Math.cos(heading), s = Math.sin(heading);
        // CELL vector (F, L) in robot frame -> field frame
        double fx = t.fwdIn * c - t.leftIn * s;
        double fy = t.fwdIn * s + t.leftIn * c;
        return new double[]{cellX - fx, cellY - fy};
    }

    // ---------- B snap: average a few frames, set x, y AND heading ----------
    private boolean snapping = false;
    private long snapStartNanos = 0;
    private final java.util.ArrayList<double[]> snapSamples = new java.util.ArrayList<>();
    private final java.util.ArrayList<Double> snapHeadings = new java.util.ArrayList<>();

    private void collectSnapFrame(double cellX, double cellY, HiveTarget target) {
        Double rowH = target.rowHeadingRad();
        snapHeadings.add(rowH);
        snapSamples.add(new double[]{cellX, cellY, target.fwdIn, target.leftIn});
        locState = "B: snapping " + snapSamples.size() + "/" + AutoAimConfig.snapFrames;
        if (snapSamples.size() < AutoAimConfig.snapFrames) return;

        // Heading: circular mean of the tag-row headings, else keep Pinpoint
        double sx = 0, sy = 0;
        int hn = 0;
        for (Double h : snapHeadings) {
            if (h == null) continue;
            sx += Math.cos(h);
            sy += Math.sin(h);
            hn++;
        }
        boolean headingFromTags = hn >= Math.max(2, snapHeadings.size() / 2);
        double heading = headingFromTags ? Math.atan2(sy, sx) : follower.pose().heading();

        // Position: average of the per-frame estimates using that heading
        double mx = 0, my = 0;
        double c = Math.cos(heading), s = Math.sin(heading);
        for (double[] k : snapSamples) {
            mx += k[0] - (k[2] * c - k[3] * s);
            my += k[1] - (k[2] * s + k[3] * c);
        }
        mx /= snapSamples.size();
        my /= snapSamples.size();

        follower.setPose(new Pose(mx, my, heading));
        poseHistory.clear();
        lastEstX = mx;
        lastEstY = my;
        lastEstErr = 0;
        locLocked = true;
        rejectStreak = 0;
        initEstimates.clear();
        snapping = false;
        locState = headingFromTags ? "snapped x/y/heading (B)" : "snapped x/y (B), heading kept";
        relocalizedThisLoop = true;
        gamepad1.rumbleBlips(headingFromTags ? 1 : 3);
    }

    private static double hiveX(HiveColor c) {
        return c == HiveColor.RED ? AutoAimConfig.redHiveX : AutoAimConfig.blueHiveX;
    }

    private static double cellY(boolean audienceSide) {
        double low = AutoAimConfig.hivePivotY - AutoAimConfig.cellOffsetIn;
        double high = AutoAimConfig.hivePivotY + AutoAimConfig.cellOffsetIn;
        return (audienceSide == AutoAimConfig.audienceIsLowY) ? low : high;
    }

    @Override
    public void loop() {

        Gamepad gp = PanelsGamepad.INSTANCE
                .getFirstManager()
                .asCombinedFTCGamepad(gamepad1);

        // ---------- Buttons ----------
        if (gp.a && !previous.a) {
            isIntake = !isIntake;
            if (isIntake) intake.startIntake(); else intake.stopIntake();
        }
        if (gp.x && !previous.x) {
            isStopper = !isStopper;
            if (isStopper) intake.stopperClose(); else intake.stopperOpen();
        }
        if (gp.y && !previous.y) {
            isShooter = !isShooter;
        }
        boolean forceSnap = gp.b && !previous.b;
        // D-pad left/right: nudge where the robot aims
        if (gp.dpad_left && !previous.dpad_left) {
            aimOffsetDeg += AutoAimConfig.aimOffsetStepDeg;
            gamepad1.rumble(0.3, 0.3, 80);
        }
        if (gp.dpad_right && !previous.dpad_right) {
            aimOffsetDeg -= AutoAimConfig.aimOffsetStepDeg;
            gamepad1.rumble(0.3, 0.3, 80);
        }
        // Back: reset aim offset
        if (gp.back && !previous.back) {
            aimOffsetDeg = 0;
            gamepad1.rumbleBlips(2);
        }
        // D-pad down: shooter -100 RPM
        if (gp.dpad_down && !previous.dpad_down) {
            shooterRpm = Math.max(0, shooterRpm - AutoAimConfig.rpmStep);
            gamepad1.rumble(0.3, 0.3, 80);
        }
        // D-pad up: shooter +100 RPM
        if (gp.dpad_up && !previous.dpad_up) {
            shooterRpm += AutoAimConfig.rpmStep;
            gamepad1.rumble(0.3, 0.3, 80);
        }
        // Left bumper: cycle which CELL to lock (auto / audience / far)
        if (gp.left_bumper && !previous.left_bumper) {
            cellChoice = cellChoice == CellChoice.AUTO ? CellChoice.AUDIENCE
                    : cellChoice == CellChoice.AUDIENCE ? CellChoice.FAR : CellChoice.AUTO;
        }

        // ---------- Vision ----------
        aprilTag.update();
        HiveTarget target = aprilTag.getCell(alliance, cellChoice);

        boolean aiming = gp.right_bumper;

        // ---------- Drive ----------
        double forward = -gp.left_stick_y;
        double strafe = gp.left_stick_x;
        double turn = gp.right_stick_x;

        // Aim trim (left = positive)
        double trimRad = Math.toRadians(aimOffsetDeg);
        // The SHOOTER (not Pedro's forward) must point at the CELL
        double shooterRad = Math.toRadians(AutoAimConfig.shooterAngleDeg);

        // ---------- Relocalization: camera corrects Pedro x/y ----------
        relocalizedThisLoop = false;
        boolean newFrame = false;
        if (target != null) {
            double cellX = hiveX(alliance);
            double cellY = cellY(target.audienceSide);
            aimX = cellX;
            aimY = cellY;
            lastCellAudience = target.audienceSide;
            seenCell = true;

            Velocity v = follower.velocity();
            boolean steady = Math.abs(Math.toDegrees(v.omega)) <= AutoAimConfig.relocMaxTurnDegPerSec
                    && Math.hypot(v.vx, v.vy) <= AutoAimConfig.relocMaxSpeedInPerSec;

            // Each camera frame is used once (the loop runs faster than the camera)
            newFrame = target.frameId != lastFrameId;
            lastFrameId = target.frameId;

            if (snapping) {
                if (newFrame) collectSnapFrame(cellX, cellY, target);
            } else if (AutoAimConfig.relocalize && newFrame && steady
                    && target.tagCount >= AutoAimConfig.relocMinTags
                    && target.distanceIn <= AutoAimConfig.relocMaxDistIn) {
                fuseCamera(cellX, cellY, target);
            }
        }

        // B: start averaging frames to set x, y and heading from the camera
        if (forceSnap) {
            snapping = true;
            snapSamples.clear();
            snapHeadings.clear();
            snapStartNanos = System.nanoTime();
            locState = "B: snapping...";
        }
        if (snapping && System.nanoTime() - snapStartNanos > 1_500_000_000L) {
            snapping = false;
            locState = snapSamples.isEmpty() ? "B: no tag in view" : "B: too few frames";
            gamepad1.rumble(0.3, 0.3, 400);
        }

        Pose pose = follower.pose();

        // Heading the robot would aim at right now (shown even without RB):
        // from robot CENTER to the CELL, not from the camera
        if (target != null) {
            desiredHeading = AprilTagSystem.wrap(
                    pose.heading() + Math.toRadians(target.bearingDeg) + trimRad - shooterRad);
        } else if (AutoAimConfig.odometryFallback) {
            desiredHeading = AprilTagSystem.wrap(
                    Math.atan2(aimY - pose.y(), aimX - pose.x()) + trimRad - shooterRad);
        } else {
            desiredHeading = null;
        }

        aimSource = "-";
        if (aiming) {
            if (target != null) {
                targetHeading = desiredHeading;
                aimSource = "camera";
            } else if (AutoAimConfig.odometryFallback) {
                // Camera lost it: aim at the CELL's field position via Pinpoint,
                // keeps tracking while driving
                targetHeading = desiredHeading;
                aimSource = seenCell ? "odometry" : "field";
            } else if (targetHeading != null) {
                aimSource = "hold";
            }
        } else if (targetHeading != null) {
            targetHeading = null;
            headingController.reset();
        }

        if (aiming && targetHeading != null) {
            headingController.kP = AutoAimConfig.headingKP;
            headingController.kD = AutoAimConfig.headingKD;
            DrivePowers locked = ManualDrive.headingLock(
                    follower,
                    headingController,
                    new DrivePowers(forward, strafe, 0),
                    targetHeading);

            // Extra push for small errors + overall cap
            double h = follower.pose().heading();
            double headingError = Math.atan2(
                    Math.sin(targetHeading - h), Math.cos(targetHeading - h));
            double aimTurn = locked.turn();
            if (Math.abs(Math.toDegrees(headingError)) > AutoAimConfig.toleranceDeg) {
                aimTurn += Math.signum(headingError) * AutoAimConfig.headingKS;
            }
            aimTurn = clamp(aimTurn, -AutoAimConfig.maxTurn, AutoAimConfig.maxTurn);

            follower.manual(forward, strafe, aimTurn);
        } else {
            follower.manual(forward, strafe, turn);
        }

        follower.update();
        recordPose();

        // ---------- Shooter ----------
        double targetRPM = shooterRpm;

        if (isShooter) {
            shooter.setVelocityLeft(targetRPM,
                    ShooterConfig.kP, ShooterConfig.kI, ShooterConfig.kD, ShooterConfig.kF);
            shooter.setVelocityRight(targetRPM,
                    ShooterConfig.kP, ShooterConfig.kI, ShooterConfig.kD, ShooterConfig.kF);
        } else {
            shooter.stopShooter();
        }

        double leftRPM = shooter.getVelocityLeft();
        double rightRPM = shooter.getVelocityRight();

        boolean onTarget = target != null && desiredHeading != null
                && Math.abs(Math.toDegrees(AprilTagSystem.wrap(desiredHeading - follower.pose().heading())))
                < AutoAimConfig.toleranceDeg;
        double allowedError = targetRPM * AutoAimConfig.rpmTolerancePercent / 100.0;
        double leftErrorPct = targetRPM > 0 ? 100.0 * (targetRPM - leftRPM) / targetRPM : 0;
        double rightErrorPct = targetRPM > 0 ? 100.0 * (targetRPM - rightRPM) / targetRPM : 0;
        boolean atSpeed = isShooter
                && targetRPM > 0
                && Math.abs(targetRPM - leftRPM) <= allowedError
                && Math.abs(targetRPM - rightRPM) <= allowedError;
        boolean aimed = aiming && onTarget && atSpeed;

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

        // ---------- Telemetry ----------
        panelsTelemetry.addData("Camera calibration", calibLoaded ? "loaded from robot" : "using Panels values");
        panelsTelemetry.addData("Alliance", alliance);
        panelsTelemetry.addData("Cell mode", cellChoice);
        panelsTelemetry.addData("Aim offset deg", aimOffsetDeg);
        panelsTelemetry.addData("Cell",
                target == null ? "none" : (target.audienceSide ? "audience" : "far"));
        panelsTelemetry.addData("Tags", target == null ? 0 : target.tagCount);
        panelsTelemetry.addData("Cell F/L/U in", target == null ? "-" : String.format("%.1f, %.1f, %.1f",
                target.fwdIn, target.leftIn, target.upIn));
        panelsTelemetry.addData("Bearing deg", target == null ? 0 : target.bearingDeg);
        panelsTelemetry.addData("Distance in", target == null ? -1 : target.distanceIn);
        Double rowH = target == null ? null : target.rowHeadingRad();
        panelsTelemetry.addData("Tag-row heading deg", rowH == null ? "-" : String.format("%.1f", Math.toDegrees(rowH)));
        panelsTelemetry.addData("Aim source", aimSource);
        panelsTelemetry.addData("Robot x/y", String.format("%.1f, %.1f", pose.x(), pose.y()));
        panelsTelemetry.addData("Aim point x/y", String.format("%.1f, %.1f", aimX, aimY));
        panelsTelemetry.addData("Relocalized", relocalizedThisLoop);
        panelsTelemetry.addData("Loc state", locState);
        panelsTelemetry.addData("Camera est x/y", String.format("%.1f, %.1f", lastEstX, lastEstY));
        panelsTelemetry.addData("Camera vs odo in", lastEstErr);
        panelsTelemetry.addData("Heading deg", Math.toDegrees(follower.pose().heading()));
        panelsTelemetry.addData("Target heading deg",
                targetHeading == null ? "-" : String.format("%.1f", Math.toDegrees(targetHeading)));
        panelsTelemetry.addData("Desired heading deg",
                desiredHeading == null ? "-" : String.format("%.1f", Math.toDegrees(desiredHeading)));
        panelsTelemetry.addData("Target RPM", targetRPM);
        panelsTelemetry.addData("Left RPM", leftRPM);
        panelsTelemetry.addData("Right RPM", rightRPM);
        panelsTelemetry.addData("Left error %", leftErrorPct);
        panelsTelemetry.addData("Right error %", rightErrorPct);
        panelsTelemetry.addData("At speed", atSpeed);
        panelsTelemetry.addData("Shooter", isShooter);
        panelsTelemetry.addData("Intake", isIntake);
        panelsTelemetry.addData("AIMED", aimed);
        panelsTelemetry.update(telemetry);

        drawField(follower.pose());

        previous.copy(gp);
    }

    private static final String CLEAR = PanelsField.INSTANCE.getTRANSPARENT();
    private static final double ROBOT_RADIUS_IN = 9;

    /** Draws robot, heading, aim point and desired heading on the Panels field. */
    private void drawField(Pose p) {
        String allianceColor = alliance == HiveColor.RED ? "#E24B4A" : "#378ADD";

        // Aim point (CELL) - filled once the camera has seen it
        field.setStyle(seenCell ? "#EF9F27" : CLEAR, "#EF9F27", 1);
        field.moveCursor(aimX, aimY);
        field.circle(4);

        // Aim line from robot to the point while RB is held
        if (targetHeading != null) {
            field.setStyle(CLEAR, "#7F77DD", 1);
            field.moveCursor(p.x(), p.y());
            field.line(aimX, aimY);
        }

        // Robot body
        field.setStyle(CLEAR, allianceColor, 1.5);
        field.moveCursor(p.x(), p.y());
        field.circle(ROBOT_RADIUS_IN);

        // Heading line
        field.setStyle(CLEAR, allianceColor, 1.5);
        field.moveCursor(p.x(), p.y());
        field.line(p.x() + ROBOT_RADIUS_IN * 1.6 * Math.cos(p.heading()),
                p.y() + ROBOT_RADIUS_IN * 1.6 * Math.sin(p.heading()));

        // Desired heading: long green line with a dot at the tip.
        // Bright while RB is held (Pedro is turning to it), faint otherwise.
        Double aimAt = targetHeading != null ? targetHeading : desiredHeading;
        if (aimAt != null) {
            String color = targetHeading != null ? "#1D9E75" : "#9FE1CB";
            double len = ROBOT_RADIUS_IN * 3.5;
            double tipX = p.x() + len * Math.cos(aimAt);
            double tipY = p.y() + len * Math.sin(aimAt);
            field.setStyle(CLEAR, color, 2);
            field.moveCursor(p.x(), p.y());
            field.line(tipX, tipY);
            field.setStyle(color, color, 1);
            field.moveCursor(tipX, tipY);
            field.circle(1.5);
        }

        field.update();
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stopShooter();
        if (intake != null) intake.stopIntake();
        if (aprilTag != null) aprilTag.stop();
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
