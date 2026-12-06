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
import org.firstinspires.ftc.teamcode.Config.ShooterConfig;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.CellChoice;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.HiveTarget;
import org.firstinspires.ftc.teamcode.RobotSystems.Intake;
import org.firstinspires.ftc.teamcode.RobotSystems.Shooter;
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.Util.calculateShootPower;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Controls (gamepad1):
 *   Right bumper (hold) - auto-aim at our HIVE's upward CELL + RPM from distance
 *   D-pad left/right/down - lock audience CELL / far CELL / back to auto
 *   A - intake on/off, X - stopper, Y - shooter on/off
 * Init: D-pad left = RED, right = BLUE.
 */
@TeleOp(name = "BioBuzz TeleOp (Auto-Aim)")
public class AutoAimTeleOp extends OpMode {

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem aprilTag;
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
    private boolean firstFix = true;
    private boolean relocalizedThisLoop = false;
    private String aimSource = "-";
    private Double desiredHeading = null; // radians, where auto-aim wants to point

    private calculateShootPower rpmCurve;
    private String rpmCurveKey = "";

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
        firstFix = true;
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
        if (gp.dpad_left && !previous.dpad_left) cellChoice = CellChoice.AUDIENCE;
        if (gp.dpad_right && !previous.dpad_right) cellChoice = CellChoice.FAR;
        if (gp.dpad_down && !previous.dpad_down) cellChoice = CellChoice.AUTO;

        // ---------- Vision ----------
        aprilTag.update();
        HiveTarget target = aprilTag.getCell(alliance, cellChoice);

        boolean aiming = gp.right_bumper;

        double txDeg = 0;
        if (target != null) {
            txDeg = target.txDeg - AutoAimConfig.txOffsetDeg;
            if (AutoAimConfig.invertTx) txDeg = -txDeg;
        }

        // ---------- Drive ----------
        double forward = -gp.left_stick_y;
        double strafe = gp.left_stick_x;
        double turn = gp.right_stick_x;

        // Aim offset in field terms (same sign convention as txDeg above)
        double offsetRad = Math.toRadians(
                AutoAimConfig.invertTx ? -AutoAimConfig.txOffsetDeg : AutoAimConfig.txOffsetDeg);

        // ---------- Relocalization: camera corrects Pedro x/y ----------
        relocalizedThisLoop = false;
        if (target != null) {
            double cellX = hiveX(alliance);
            double cellY = cellY(target.audienceSide);
            aimX = cellX;
            aimY = cellY;
            lastCellAudience = target.audienceSide;
            seenCell = true;

            double dIn = target.distanceCm / 2.54 + AutoAimConfig.cameraForwardIn;
            Velocity v = follower.velocity();
            boolean steady = Math.abs(Math.toDegrees(v.omega)) <= AutoAimConfig.relocMaxTurnDegPerSec
                    && Math.hypot(v.vx, v.vy) <= AutoAimConfig.relocMaxSpeedInPerSec;
            if (AutoAimConfig.relocalize
                    && (steady || firstFix)
                    && target.tagCount >= AutoAimConfig.relocMinTags
                    && dIn <= AutoAimConfig.relocMaxDistIn) {
                Pose p = follower.pose();
                // Direction from robot to CELL (true bearing, no aim offset)
                double bearing = p.heading() - Math.toRadians(txDeg) - offsetRad;
                double estX = cellX - dIn * Math.cos(bearing);
                double estY = cellY - dIn * Math.sin(bearing);
                double a = firstFix ? 1.0 : AutoAimConfig.relocBlend;
                follower.setPose(new Pose(
                        p.x() + a * (estX - p.x()),
                        p.y() + a * (estY - p.y()),
                        p.heading()));
                firstFix = false;
                relocalizedThisLoop = true;
            }
        }

        Pose pose = follower.pose();

        // Heading the robot would aim at right now (shown even without RB)
        if (target != null) {
            desiredHeading = pose.heading() - Math.toRadians(txDeg);
        } else if (AutoAimConfig.odometryFallback) {
            desiredHeading = Math.atan2(aimY - pose.y(), aimX - pose.x()) + offsetRad;
        } else {
            desiredHeading = null;
        }

        aimSource = "-";
        if (aiming) {
            if (target != null) {
                // Camera sees it: precise aim from tx
                targetHeading = pose.heading() - Math.toRadians(txDeg);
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

        // ---------- Shooter ----------
        double targetRPM = AutoAimConfig.fallbackRPM;
        if (AutoAimConfig.autoRPMEnabled && aiming && target != null) {
            calculateShootPower curve = getRpmCurve();
            if (curve != null) {
                targetRPM = clamp(curve.calculateVelocity(target.distanceCm),
                        AutoAimConfig.minRPM, AutoAimConfig.maxRPM);
            }
        }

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

        boolean onTarget = target != null && Math.abs(txDeg) < AutoAimConfig.toleranceDeg;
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
        panelsTelemetry.addData("Alliance", alliance);
        panelsTelemetry.addData("Cell mode", cellChoice);
        panelsTelemetry.addData("Cell",
                target == null ? "none" : (target.audienceSide ? "audience" : "far"));
        panelsTelemetry.addData("Tags", target == null ? 0 : target.tagCount);
        panelsTelemetry.addData("tx", txDeg);
        panelsTelemetry.addData("ty", target == null ? 0 : target.tyDeg);
        panelsTelemetry.addData("Distance cm", target == null ? -1 : target.distanceCm);
        panelsTelemetry.addData("Aim source", aimSource);
        panelsTelemetry.addData("Robot x/y", String.format("%.1f, %.1f", pose.x(), pose.y()));
        panelsTelemetry.addData("Aim point x/y", String.format("%.1f, %.1f", aimX, aimY));
        panelsTelemetry.addData("Relocalized", relocalizedThisLoop);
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

    /** Rebuilds the polynomial only when the config table changes. */
    private calculateShootPower getRpmCurve() {
        String key = AutoAimConfig.d1 + "," + AutoAimConfig.rpm1 + ","
                + AutoAimConfig.d2 + "," + AutoAimConfig.rpm2 + ","
                + AutoAimConfig.d3 + "," + AutoAimConfig.rpm3 + ","
                + AutoAimConfig.d4 + "," + AutoAimConfig.rpm4 + ","
                + AutoAimConfig.d5 + "," + AutoAimConfig.rpm5;

        if (!key.equals(rpmCurveKey)) {
            rpmCurve = new calculateShootPower.Builder()
                    .addSample(AutoAimConfig.d1, AutoAimConfig.rpm1)
                    .addSample(AutoAimConfig.d2, AutoAimConfig.rpm2)
                    .addSample(AutoAimConfig.d3, AutoAimConfig.rpm3)
                    .addSample(AutoAimConfig.d4, AutoAimConfig.rpm4)
                    .addSample(AutoAimConfig.d5, AutoAimConfig.rpm5)
                    .build();
            rpmCurveKey = key;
        }
        return rpmCurve;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
