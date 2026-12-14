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
import org.firstinspires.ftc.teamcode.RobotSystems.Intake;
import org.firstinspires.ftc.teamcode.RobotSystems.Shooter;
import org.firstinspires.ftc.teamcode.Util.FieldDrawer;
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.Util.ShotTable;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * RED autonomous (no camera, no auto-aim):
 *   1. drive to the shoot spot, shoot the preload
 *   2. drive to the wall (intake on), then collect along it slowly
 *   3. park (intake still on until parked)
 */
@Configurable
@Autonomous(name = "Auto RED", group = "Autonomous")
public class AutoRed extends LinearOpMode {

    // ---------- Settings (change live in Panels) ----------

    // Shot: robot heading. The shooter is on the back.
    public static double shootHeadingDeg = 270;
    // Distance to the CELL is measured by the Limelight; this is only used
    // if the camera doesn't see the tags.
    public static double shootDistanceIn = 44.7;

    // Timing
    public static double feedTimeMs = 4000;   // how long balls are fed into the shooter
    public static double spinUpMaxMs = 2500;  // shoot anyway after waiting this long
    public static double pathMaxMs = 7000;    // give up on a path after this long

    // Wait at the end of the collect path (intake still on) before parking
    public static double collectPauseMs = 1000;

    // Speed limit while collecting along the wall, inches per second
    // (full speed is about 60).
    public static double collectSpeedInPerSec = 17;

    // ---------- Points ----------

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Start and shoot spot (facing the audience wall, shooter toward the hive)
    private final Pose startPose = poseFactory.of(56, 9, 270);
    private final Pose shootSpot = poseFactory.of(56, 16, 270);

    // Approach path: curve to the wall (facing 180 the whole way)
    private final Pose approachStartPose = poseFactory.of(56, 14, 180);
    private final Pose approachControl1 = poseFactory.of(39.2201, 22, 0);
    private final Pose approachControl2 = poseFactory.of(33, 24, 0);
    private final Pose approachEndPose = poseFactory.of(25, 17.6, 180);

    // Collect path: straight line along the wall, slow
    private final Pose collectEndPose = poseFactory.of(11.48, 16.7, 180);

    // Parking path: the robot turns from 180 to 270 on the way
    private final Pose parkPose = poseFactory.of(12, 90, 270);
    private final Pose parkControl1 = poseFactory.of(37.7926, 15.1091, 0);
    private final Pose parkControl2 = poseFactory.of(19.1451, 54.3956, 0);
    private final Pose parkFacing180 = poseFactory.of(12, 90, 180);
    private final Pose parkFacing270 = poseFactory.of(12, 90, 270);

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem aprilTag;
    private FieldDrawer fieldDrawer;
    private Path[] pathsToDraw;
    private String currentStep = "init";

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        CameraCalibrationStore.load();
        aprilTag = new AprilTagSystem(hardwareMap);

        follower.setPose(startPose);
        follower.update();
        intake.stopperClose();

        fieldDrawer = new FieldDrawer();

        // Show the planned paths on the Panels field already during INIT
        while (!isStarted() && !isStopRequested()) {
            pathsToDraw = allPaths();
            fieldDrawer.drawPaths(startPose, pathsToDraw);
            telemetry.addLine("Auto RED ready");
            telemetry.update();
            sleep(100);
        }
        if (isStopRequested()) return;
        pathsToDraw = allPaths();

        // 1. Shoot the preload
        drive("going to shoot spot", pathToShootSpot());
        shoot("shooting", shootSpot, shootHeadingDeg, shootDistanceIn);

        // 2. Approach the wall, then collect along it slowly (intake on for both)
        intake.startIntake();
        drive("approaching the wall", pathApproach());
        drive("collecting", pathCollect());
        pause("collecting - waiting", collectPauseMs);

        // 3. Park (intake keeps running the whole way)
        drive("parking", pathPark());

        // Parked: everything off, balls stay behind the closed stopper
        intake.stopIntake();
        shooter.stopShooter();
        follower.stop();
        aprilTag.stop();
    }

    /** Follow one path until it finishes (or takes too long). */
    private void drive(String stepName, Path path) {
        if (!opModeIsActive()) return;
        currentStep = stepName;
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        do {
            updateRobot();
        } while (opModeIsActive() && follower.isBusy() && timer.milliseconds() < pathMaxMs);
    }

    /** Stay where we are for a while (the follower keeps holding the end point). */
    private void pause(String stepName, double ms) {
        if (!opModeIsActive()) return;
        currentStep = stepName;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < ms) {
            updateRobot();
        }
    }

    /**
     * Hold the spot at a fixed heading, measure the distance to the CELL with the
     * Limelight, spin up for that distance, then feed.
     */
    private void shoot(String stepName, Pose spot, double headingDeg, double fallbackDistanceIn) {
        if (!opModeIsActive()) return;
        currentStep = stepName;
        intake.stopperClose();
        intake.startIntake(); // runs for the whole shot (spin-up + feeding)

        double heading = Math.toRadians(headingDeg);
        follower.hold(new Pose(spot.x(), spot.y(), heading));

        Double measuredIn = null; // smoothed camera distance
        double rpm = rpmFor(fallbackDistanceIn);

        ElapsedTime timer = new ElapsedTime();
        boolean readyToShoot = false;
        while (opModeIsActive() && !readyToShoot && timer.milliseconds() < spinUpMaxMs) {
            aprilTag.update();
            HiveTarget target = aprilTag.getCell(HiveColor.RED, CellChoice.AUTO);
            if (target != null) {
                measuredIn = measuredIn == null
                        ? target.distanceIn : measuredIn + 0.3 * (target.distanceIn - measuredIn);
            }
            double distanceIn = measuredIn != null ? measuredIn : fallbackDistanceIn;
            rpm = rpmFor(distanceIn);
            telemetry.addData("Shot distance in", "%.1f (%s)", distanceIn,
                    measuredIn != null ? "camera" : "fixed - no tags seen");

            shooter.setRPM(rpm);
            updateRobot();
            double headingError = heading - follower.pose().heading();
            headingError = Math.atan2(Math.sin(headingError), Math.cos(headingError));
            readyToShoot = shooter.isAtSpeed(rpm, AutoAimConfig.rpmTolerancePercent)
                    && Math.abs(Math.toDegrees(headingError)) < 3
                    && timer.milliseconds() > 300;
        }

        // Feed the balls (RPM stays what it was when we got ready)
        intake.stopperOpen();
        timer.reset();
        while (opModeIsActive() && timer.milliseconds() < feedTimeMs) {
            shooter.setRPM(rpm);
            updateRobot();
        }

        intake.stopperClose();
        intake.stopIntake();
        shooter.stopShooter();
    }

    private double rpmFor(double distanceIn) {
        return AutoAimConfig.rpmByDistance ? ShotTable.rpmFor(distanceIn) : AutoAimConfig.shooterRPM;
    }

    /** One loop: move the robot, draw it, show the numbers. */
    private void updateRobot() {
        follower.update();
        fieldDrawer.drawPaths(follower.pose(), pathsToDraw);
        telemetry.addData("Step", currentStep);
        telemetry.addData("x / y", "%.1f / %.1f", follower.pose().x(), follower.pose().y());
        telemetry.addData("Heading deg", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("RPM L / R", "%.0f / %.0f",
                shooter.getVelocityLeft(), shooter.getVelocityRight());
        telemetry.update();
    }

    // ---------- Paths ----------

    public Path pathToShootSpot() {
        return Paths.line(startPose, shootSpot).linear(startPose, shootSpot);
    }

    private Path[] allPaths() {
        return new Path[]{pathToShootSpot(), pathApproach(), pathCollect(), pathPark()};
    }

    public Path pathApproach() {
        // Heading is 180 along the whole path (the robot turns as it starts)
        return Paths.curve(approachStartPose, approachControl1, approachControl2, approachEndPose)
                .constant(approachEndPose);
    }

    public Path pathCollect() {
        return Paths.line(approachEndPose, collectEndPose)
                .constant(collectEndPose)
                .with(Constants.foresightConfig.maxVelocityConstraint.at(collectSpeedInPerSec));
    }

    public Path pathPark() {
        return Paths.curve(collectEndPose, parkControl1, parkControl2, parkPose).heading(
                Interpolator.piecewise()
                        .until(0.2, Interpolator.linear(parkFacing180, parkFacing180))
                        .until(0.5, Interpolator.linear(parkFacing180, parkFacing270))
                        .until(1, Interpolator.linear(parkFacing270, parkFacing270)));
    }
}
