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
import org.firstinspires.ftc.teamcode.RobotSystems.Intake;
import org.firstinspires.ftc.teamcode.RobotSystems.Shooter;
import org.firstinspires.ftc.teamcode.Util.FieldDrawer;
import org.firstinspires.ftc.teamcode.Util.ShotTable;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * RED autonomous (no camera, no auto-aim):
 *   1. path1, shoot the preload
 *   2. path2 with the intake on
 *   3. path3 with the intake off - ends parked (no shot)
 */
@Configurable
@Autonomous(name = "Auto RED", group = "Autonomous")
public class AutoRed extends LinearOpMode {

    // Fixed robot heading and distance to the CELL for the shot.
    // The shooter is on the back of the robot.
    public static double shot1HeadingDeg = 270, shot1DistanceIn = 44.7;

    public static double feedMs = 2000;          // how long to feed balls into the shooter
    public static double spinUpTimeoutMs = 2500; // shoot anyway after this
    public static double pathTimeoutMs = 7000;   // don't get stuck on a path

    // Wall clearance: turn this far from the wall, collect at this y (robot CENTER).
    // y must be at least half the robot's width or it scrapes the wall.
    public static double turnY = 16;
    public static double collectY = 8;
    // path2 speed limit, inches per second (full speed is about 60)
    public static double collectSpeed = 20;

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private String step = "init";
    private FieldDrawer fieldDrawer;
    private Path[] drawnPaths;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 9, 270);
    private final Pose path1 = poseFactory.of(56, 14, 270);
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

        follower.setPose(start);
        follower.update();
        intake.stopperClose();

        fieldDrawer = new FieldDrawer();

        // Show the planned paths on the Panels field already during INIT
        while (!isStarted() && !isStopRequested()) {
            drawnPaths = new Path[]{path1(), path2(), path3()};
            fieldDrawer.drawPaths(start, drawnPaths);
            telemetry.addLine("Auto RED ready");
            telemetry.update();
            sleep(100);
        }
        if (isStopRequested()) return;
        drawnPaths = new Path[]{path1(), path2(), path3()};

        // 1. Preload
        drive("path1", path1());
        shoot("shoot preload", path1, shot1HeadingDeg, shot1DistanceIn);

        // Turn to the collecting heading away from the wall, before path2
        turnTo("turn", 56, turnY, 180);

        // 2 + 3. Collect
        intake.startIntake();
        drive("path2 (intake)", path2());
        intake.stopIntake();
        drive("path3 (park)", path3());

        // Parked: everything off, balls stay behind the closed stopper

        intake.stopIntake();
        shooter.stopShooter();
        follower.stop();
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

    /** Move/turn to a pose and wait until the heading is there (or 2 s). */
    private void turnTo(String name, double x, double y, double headingDeg) {
        if (!opModeIsActive()) return;
        step = name;
        Pose goal = poseFactory.of(x, y, headingDeg);
        follower.hold(goal);
        ElapsedTime timer = new ElapsedTime();
        double error;
        do {
            tick();
            error = goal.heading() - follower.pose().heading();
            error = Math.atan2(Math.sin(error), Math.cos(error));
        } while (opModeIsActive() && timer.milliseconds() < 2000
                && (Math.abs(Math.toDegrees(error)) > 5 || Math.abs(follower.pose().y() - y) > 1.5));
    }

    /** Hold the spot at a fixed heading, spin up for the distance, then feed. */
    private void shoot(String name, Pose spot, double headingDeg, double distanceIn) {
        if (!opModeIsActive()) return;
        step = name;
        intake.stopperClose();
        intake.startIntake(); // runs for the whole shot (spin-up + feeding)

        double heading = Math.toRadians(headingDeg);
        follower.hold(new Pose(spot.x(), spot.y(), heading));
        double rpm = AutoAimConfig.rpmByDistance
                ? ShotTable.rpmFor(distanceIn) : AutoAimConfig.shooterRPM;

        ElapsedTime timer = new ElapsedTime();
        boolean ready = false;
        while (opModeIsActive() && !ready && timer.milliseconds() < spinUpTimeoutMs) {
            shooter.setRPM(rpm);
            tick();
            double error = heading - follower.pose().heading();
            error = Math.atan2(Math.sin(error), Math.cos(error));
            ready = shooter.isAtSpeed(rpm, AutoAimConfig.rpmTolerancePercent)
                    && Math.abs(Math.toDegrees(error)) < 3
                    && timer.milliseconds() > 300;
        }

        // Feed
        intake.stopperOpen();
        timer.reset();
        while (opModeIsActive() && timer.milliseconds() < feedMs) {
            shooter.setRPM(rpm);
            tick();
        }

        intake.stopperClose();
        intake.stopIntake();
        shooter.stopShooter();
    }

    private void tick() {
        follower.update();
        fieldDrawer.drawPaths(follower.pose(), drawnPaths);
        telemetry.addData("Step", step);
        telemetry.addData("x / y", "%.1f / %.1f", follower.pose().x(), follower.pose().y());
        telemetry.addData("Heading deg", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("RPM L / R", "%.0f / %.0f",
                shooter.getVelocityLeft(), shooter.getVelocityRight());
        telemetry.update();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    private Pose collectEnd() {
        return poseFactory.of(9, collectY, 180);
    }

    public Path path2() {
        // Already facing 180: keep that heading, drive slowly while collecting
        Pose from = poseFactory.of(56, turnY, 180);
        Pose control = poseFactory.of(40, collectY, 0);
        return Paths.curve(from, control, collectEnd())
                .linear(from, collectEnd())
                .with(Constants.foresightConfig.maxVelocityConstraint.at(collectSpeed));
    }

    public Path path3() {
        return Paths.curve(collectEnd(), point3Control1, point3Control2, point3).heading(
                Interpolator.piecewise()
                        .until(0.2, Interpolator.linear(point3Segment1Start, point3Segment1End))
                        .until(0.5, Interpolator.linear(point3Segment2Start, point3Segment2End))
                        .until(1, Interpolator.linear(point3Segment3Start, point3Segment3End)));
    }
}
