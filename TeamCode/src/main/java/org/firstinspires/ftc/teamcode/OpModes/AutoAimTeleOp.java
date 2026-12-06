package org.firstinspires.ftc.teamcode.OpModes;

import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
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

    private HiveColor alliance = HiveColor.RED;
    private CellChoice cellChoice = CellChoice.AUTO;

    private final PIDController headingController =
            new PIDController(AutoAimConfig.headingKP, 0, AutoAimConfig.headingKD);
    private Double targetHeading = null; // radians, field frame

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

        if (aiming) {
            // Convert the camera angle into a field heading once per frame,
            // then let Pedro hold that heading on Pinpoint (fast, smooth).
            if (target != null) {
                targetHeading = follower.pose().heading() - Math.toRadians(txDeg);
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
        panelsTelemetry.addData("Heading deg", Math.toDegrees(follower.pose().heading()));
        panelsTelemetry.addData("Target heading deg",
                targetHeading == null ? "-" : String.format("%.1f", Math.toDegrees(targetHeading)));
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

        previous.copy(gp);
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
