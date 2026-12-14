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
 * RED autonomous with two shots (no camera aiming; the camera only measures
 * the distance for the RPM):
 *   1. drive to the first shoot spot, shoot the preload
 *   2. approach the wall and collect along it (intake on, slow), wait a moment
 *   3. cross the field to the second shoot spot, shoot
 *   4. line up with the far-wall flower, drive in, then finish (intake on until the end)
 */
@Configurable
@Autonomous(name = "Auto RED 2 shots", group = "Autonomous")
public class AutoRedTwoShots extends LinearOpMode {

    // ---------- Settings (change live in Panels) ----------

    // Shots: robot heading. The shooter is on the back.
    public static double firstShotHeadingDeg = 270;
    public static double secondShotHeadingDeg = 90;
    // Distance to the CELL is measured by the Limelight; this is only used
    // if the camera doesn't see the tags (the same distance for both shots).
    public static double shootDistanceIn = 44.7;

    // Timing
    public static double feedTimeMs = 4000;   // how long balls are fed into the shooter
    public static double spinUpMaxMs = 2500;  // shoot anyway after waiting this long
    public static double pathMaxMs = 7000;    // give up on a path after this long

    // Wait at the end of the collect path (intake still on) before crossing
    public static double collectPauseMs = 1000;

    // Speed limit while collecting (path3 and the drive into the flower),
    // inches per second (full speed is about 60).
    public static double collectSpeedInPerSec = 17;

    // ---------- Points ----------

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Start and first shoot spot (facing the audience wall, shooter toward the hive)
    private final Pose startPose = poseFactory.of(56, 9, 270);
    private final Pose firstShootSpot = poseFactory.of(56, 16, 270);

    // Approach path: curve to the wall (facing 180 the whole way)
    private final Pose approachStartPose = poseFactory.of(56, 16, 180);
    private final Pose approachControl1 = poseFactory.of(39.2201, 22, 0);
    private final Pose approachControl2 = poseFactory.of(33, 24, 0);
    private final Pose approachEndPose = poseFactory.of(25, 17.6, 180);

    // Collect path: straight line along the wall, slow
    private final Pose collectEndPose = poseFactory.of(11.48, 16.7, 180);

    // Cross path: along the left wall to the far side; turns from 180 to 90 on the way
    private final Pose crossControl1 = poseFactory.of(37.7926, 15.1091, 0);
    private final Pose crossControl2 = poseFactory.of(19.1451, 54.3956, 0);
    private final Pose crossControl3 = poseFactory.of(22.7787, 96.8362, 0);
    private final Pose secondShootSpot = poseFactory.of(56, 127, 90);
    private final Pose secondSpotFacing180 = poseFactory.of(56, 127, 180);
    private final Pose secondSpotFacing90 = poseFactory.of(56, 127, 90);

    // Far side: line up with the flower, drive in, then go to the finish
    private final Pose flowerAlignPose = poseFactory.of(48, 127, 90);
    private final Pose flowerEndPose = poseFactory.of(48, 134, 90);
    private final Pose finishPose = poseFactory.of(14, 125, 90);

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
            telemetry.addLine("Auto RED 2 shots ready");
            telemetry.update();
            sleep(100);
        }
        if (isStopRequested()) return;
        pathsToDraw = allPaths();

        // 1. Shoot the preload
        drive("going to first shoot spot", pathToFirstShootSpot());
        shoot("first shot", firstShootSpot, firstShotHeadingDeg, shootDistanceIn);

        // 2. Approach the wall, then collect along it slowly (intake on for both)
        intake.startIntake();
        drive("approaching the wall", pathApproach());
        drive("collecting", pathCollect());
        pause("collecting - waiting", collectPauseMs);

        // 3. Cross to the far side (intake keeps running) and shoot
        drive("crossing the field", pathCross());
        shoot("second shot", secondShootSpot, secondShotHeadingDeg, shootDistanceIn);

        // 4. Flower and finish (intake on again until the end)
        intake.startIntake();
        drive("lining up with the flower", pathLineUpWithFlower());
        drive("driving into the flower", pathIntoFlower());
        drive("going to the finish", pathToFinish());

        // Done: everything off, balls stay behind the closed stopper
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

    private Path[] allPaths() {
        return new Path[]{pathToFirstShootSpot(), pathApproach(), pathCollect(), pathCross(),
                pathLineUpWithFlower(), pathIntoFlower(), pathToFinish()};
    }

    public Path pathToFirstShootSpot() {
        return Paths.line(startPose, firstShootSpot).linear(startPose, firstShootSpot);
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

    public Path pathCross() {
        return Paths.curve(collectEndPose, crossControl1, crossControl2, crossControl3, secondShootSpot)
                .heading(Interpolator.piecewise()
                        .until(0.2, Interpolator.linear(secondSpotFacing180, secondSpotFacing180))
                        .until(0.5, Interpolator.linear(secondSpotFacing180, secondSpotFacing90))
                        .until(1, Interpolator.linear(secondSpotFacing90, secondSpotFacing90)));
    }

    public Path pathLineUpWithFlower() {
        return Paths.line(secondShootSpot, flowerAlignPose).linear(secondShootSpot, flowerAlignPose);
    }

    public Path pathIntoFlower() {
        return Paths.line(flowerAlignPose, flowerEndPose)
                .linear(flowerAlignPose, flowerEndPose)
                .with(Constants.foresightConfig.maxVelocityConstraint.at(collectSpeedInPerSec));
    }

    public Path pathToFinish() {
        return Paths.line(flowerEndPose, finishPose).linear(flowerEndPose, finishPose);
    }
}
