package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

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
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.Util.ShotDistance;
import org.firstinspires.ftc.teamcode.Util.ShotTable;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * RED autonomous:
 *   1. path1, aim, shoot the preload (audience CELL)
 *   2. path2 with the intake on
 *   3. path3 with the intake on
 *   4. aim and shoot what was collected
 */
@Configurable
@Autonomous(name = "Auto RED", group = "Autonomous")
public class AutoRed extends LinearOpMode {

    public static double feedMs = 2000;       // how long to feed balls into the shooter
    public static double spinUpTimeoutMs = 2500; // shoot anyway after this
    public static double pathTimeoutMs = 7000;   // don't get stuck on a path

    private static final HiveColor ALLIANCE = HiveColor.RED;

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem aprilTag;
    private HiveLocalizer localizer;
    private final AutoAim autoAim = new AutoAim();
    private ShotDistance shotDistance = new ShotDistance();
    private HiveTarget target;
    private String step = "init";
    private Double heldHeading = null;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 9, 270);
    private final Pose path1 = poseFactory.of(56, 14, 270);
    private final Pose point2Start = poseFactory.of(56, 14, 180);
    private final Pose point2 = poseFactory.of(9, 7, 180);
    private final Pose point2Control1 = poseFactory.of(40, 7, 0);
    private final Pose point3 = poseFactory.of(12, 90, 270);
    private final Pose point3Control1 = poseFactory.of(37.7926, 15.1091, 0);
    private final Pose point3Control2 = poseFactory.of(19.1451, 54.3956, 0);
    private final Pose point3Segment1Start = poseFactory.of(12, 90, 180);
    private final Pose point3Segment1End = poseFactory.of(12, 90, 180);
    private final Pose point3Segment2Start = poseFactory.of(12, 90, 180);
    private final Pose point3Segment2End = poseFactory.of(12, 90, 270);
    private final Pose point3Segment3Start = poseFactory.of(12, 90, 270);
    private final Pose point3Segment3End = poseFactory.of(12, 90, 270);

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        CameraCalibrationStore.load();
        aprilTag = new AprilTagSystem(hardwareMap);
        localizer = new HiveLocalizer(follower);
        // The paths are written in field coordinates
        HiveField.setPedroIsField(true);

        localizer.reset(start);
        follower.update();
        intake.stopperClose();

        telemetry.addLine("Auto RED ready");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        autoAim.reset(ALLIANCE);

        // 1. Preload
        drive("path1", path1());
        shoot("shoot preload", true);

        // 2 + 3. Collect
        intake.startIntake();
        drive("path2 (intake)", path2());
        drive("path3 (intake)", path3());

        // 4. Shoot what we collected. Near y=90 the far CELL is the closer one;
        // the camera takes over if it sees which CELL is really up.
        shoot("shoot collected", false);

        intake.stopIntake();
        shooter.stopShooter();
        follower.stop();
        aprilTag.stop();
    }

    /** Follow one path until it finishes (or times out). */
    private void drive(String name, Path path) {
        if (!opModeIsActive()) return;
        step = name;
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        do {
            tick();
        } while (opModeIsActive() && follower.isBusy() && timer.milliseconds() < pathTimeoutMs);
    }

    /** Turn the shooter to the CELL, spin up from the distance table, then feed. */
    private void shoot(String name, boolean audienceCell) {
        if (!opModeIsActive()) return;
        step = name;
        intake.stopperClose();
        autoAim.setDefaultCell(ALLIANCE, audienceCell);
        shotDistance = new ShotDistance();
        heldHeading = null;

        Pose spot = follower.pose(); // hold this position while turning
        ElapsedTime timer = new ElapsedTime();
        boolean ready = false;

        while (opModeIsActive() && !ready && timer.milliseconds() < spinUpTimeoutMs) {
            tick();
            double rpm = aimAndSpin(spot);
            ready = shooter.isAtSpeed(rpm, AutoAimConfig.rpmTolerancePercent)
                    && autoAim.isOnTarget(localizer.getPose())
                    && timer.milliseconds() > 300;
        }

        // Feed
        intake.stopperOpen();
        intake.startIntake();
        timer.reset();
        while (opModeIsActive() && timer.milliseconds() < feedMs) {
            tick();
            aimAndSpin(spot);
        }

        intake.stopperClose();
        intake.stopIntake();
        shooter.stopShooter();
    }

    /** Hold position with the shooter pointed at the CELL; returns the target RPM. */
    private double aimAndSpin(Pose spot) {
        Pose pose = localizer.getPose();
        Double heading = autoAim.getDesiredHeading();
        if (heading != null) {
            double h = localizer.toPedroHeading(heading);
            // Re-issue the hold only when the aim really changed
            if (heldHeading == null
                    || Math.abs(AprilTagSystem.wrap(h - heldHeading)) > Math.toRadians(0.75)) {
                follower.hold(new Pose(spot.x(), spot.y(), h));
                heldHeading = h;
            }
        }

        Double distance = shotDistance.update(target, autoAim, pose);
        if (distance == null) {
            distance = Math.hypot(autoAim.getAimX() - pose.x(), autoAim.getAimY() - pose.y());
        }
        double rpm = ShotTable.rpmFor(distance);
        shooter.setRPM(rpm);

        telemetry.addData("Distance in", distance);
        telemetry.addData("Target RPM", rpm);
        telemetry.addData("RPM L / R", "%.0f / %.0f",
                shooter.getVelocityLeft(), shooter.getVelocityRight());
        return rpm;
    }

    /** One loop: camera, localization, aim, follower, telemetry. */
    private void tick() {
        aprilTag.update();
        target = aprilTag.getCell(ALLIANCE, CellChoice.AUTO);
        double cellY = target != null ? HiveField.cellY(target.audienceSide) : 0;
        localizer.update(target, HiveField.cellX(ALLIANCE), cellY, false);

        follower.update();
        localizer.recordPose();
        autoAim.update(target, ALLIANCE, localizer.getPose(), localizer.isLocked(),
                AutoAimConfig.txOffsetDeg, follower.velocity().omega);

        telemetry.addData("Step", step);
        telemetry.addData("x / y", "%.1f / %.1f", follower.pose().x(), follower.pose().y());
        telemetry.addData("Heading deg", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Camera", target == null ? "no tags" : "CELL " + (target.audienceSide ? "audience" : "far"));
        telemetry.update();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3Control2, point3).heading(
                Interpolator.piecewise()
                        .until(0.2, Interpolator.linear(point3Segment1Start, point3Segment1End))
                        .until(0.5, Interpolator.linear(point3Segment2Start, point3Segment2End))
                        .until(1, Interpolator.linear(point3Segment3Start, point3Segment3End)));
    }
}
