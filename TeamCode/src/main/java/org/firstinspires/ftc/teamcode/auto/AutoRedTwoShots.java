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
import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * RED autonomous, two shots: shoot, collect at the wall, shoot on the far side, park.
 */
@Configurable
@Autonomous(name = "Auto RED 2 shots", group = "Autonomous")
public class AutoRedTwoShots extends LinearOpMode {

    // ===== Settings (can also be changed in Panels) =====
    public static double firstShotMs = 4000;   // how long it shoots before driving on (first shot)
    public static double secondShotMs = 6000;  // how long it shoots before driving on (second shot)
    public static double pathMaxMs = 10000;   // give up on a path after this
    public static double arriveToleranceIn = 3; // how close counts as arrived
    public static double waitAtWallMs = 2000;  // wait at the collect point
    public static double shootDistanceIn = 44.7; // shot distance if the camera sees nothing (inches)

    // ===== Points: (x, y, heading in degrees) =====
    private final PoseFactory pose = PoseFactory.degrees();

    private final Pose start = pose.of(56, 9, 270);
    private final Pose shot1 = pose.of(56, 14, 270);

    private final Pose wallStart = pose.of(56, 14, 180);
    private final Pose wallControl = pose.of(40, 7, 0);
    private final Pose wall = pose.of(9, 7, 180);

    private final Pose cross1 = pose.of(37.7926, 15.1091, 0);
    private final Pose cross2 = pose.of(19.1451, 54.3956, 0);
    private final Pose cross3 = pose.of(22.7787, 96.8362, 0);
    private final Pose shot2 = pose.of(55.9193, 122, 90);
    private final Pose face180 = pose.of(0, 0, 180); // only the heading is used
    private final Pose face90 = pose.of(0, 0, 90);   // only the heading is used

    private final Pose park = pose.of(11.7444, 121.6636, 90);

    // ===== Paths =====
    // line = straight. curve = curve (the middle points "pull" it).
    // constant = same heading all the way. linear = turns gradually from one heading to another.
    private final Path path1 = Paths.line(start, shot1).linear(start, shot1);

    private final Path path2 = Paths.curve(wallStart, wallControl, wall).constant(wall);

    // Far side: 180 at first, turns to 90 between 20% and 50% of the way
    private final Path path3 = Paths.curve(wall, cross1, cross2, cross3, shot2).heading(
            Interpolator.piecewise()
                    .until(0.2, Interpolator.linear(face180, face180))
                    .until(0.5, Interpolator.linear(face180, face90))
                    .until(1, Interpolator.linear(face90, face90)));

    private final Path path4 = Paths.line(shot2, park).linear(shot2, park);

    private Follower follower;   // driving (Pedro)
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem camera;
    private FieldDrawer drawer;  // field drawing in Panels

    @Override
    public void runOpMode() {
        // ===== Setup (INIT) =====
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        CameraCalibrationStore.load();
        camera = new AprilTagSystem(hardwareMap);
        drawer = new FieldDrawer();

        follower.setPose(start);
        follower.update();
        intake.stopperClose();

        // Until START: show the paths on the field
        while (!isStarted() && !isStopRequested()) {
            drawer.drawPaths(start, path1, path2, path3, path4);
            telemetry.addLine("Auto RED 2 shots ready");
            telemetry.update();
            sleep(100);
        }
        if (isStopRequested()) return;

        // ===== The autonomous: one line per action =====
        intake.startIntake();
        drive(path1);              // to the first shoot spot
        shoot(shot1, firstShotMs);

        intake.startIntake();      // collect
        drive(path2);              // to the wall
        waitMs(waitAtWallMs);

        drive(path3);              // to the second shoot spot
        shoot(shot2, secondShotMs);

        intake.startIntake();
        drive(path4);              // park

        // ===== End: turn everything off =====
        intake.stopIntake();
        shooter.stopShooter();
        follower.stop();
        camera.stop();
    }

    // ===== Actions =====

    /** Drive a path and wait until it ends. */
    private void drive(Path path) {
        if (!opModeIsActive()) return;
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        do {
            update();
        } while (opModeIsActive() && follower.isBusy() && timer.milliseconds() < pathMaxMs);
    }

    /** Wait in place (milliseconds). */
    private void waitMs(double ms) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < ms) {
            update();
        }
    }

    /** Hold the point and heading, spin up the shooter, and shoot. */
    private void shoot(Pose spot, double feedMs) {
        if (!opModeIsActive()) return;

        intake.stopperClose();
        intake.startIntake();
        follower.hold(spot);

        double distance = shootDistanceIn;
        double rpm = Shooter.rpmForDistance(distance);
        boolean cameraSaw = false;

        // Step 1: open the stopper only when the shooter is at speed, the robot is at
        // the point and facing the right way. No time limit (the intake is already on).
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive()) {
            camera.update();
            HiveTarget target = camera.getCell(HiveColor.RED, CellChoice.AUTO);
            if (target != null) {
                // first reading is taken as is, later ones are smoothed
                distance = cameraSaw ? distance + 0.3 * (target.distanceIn - distance) : target.distanceIn;
                cameraSaw = true;
            }
            rpm = Shooter.rpmForDistance(distance);
            shooter.setRPM(rpm);
            update();

            // heading error in degrees (-180 to 180)
            double error = spot.heading() - follower.pose().heading();
            error = Math.toDegrees(Math.atan2(Math.sin(error), Math.cos(error)));

            boolean atSpeed = shooter.isAtSpeed(rpm, AutoAimConfig.rpmTolerancePercent);
            boolean atPoint = Math.hypot(spot.x() - follower.pose().x(),
                    spot.y() - follower.pose().y()) < arriveToleranceIn;
            if (atSpeed && atPoint && Math.abs(error) < 3 && timer.milliseconds() > 300) break;
        }

        // Step 2: open the stopper and feed
        intake.stopperOpen();
        timer.reset();
        while (opModeIsActive() && timer.milliseconds() < feedMs) {
            shooter.setRPM(rpm);
            update();
        }

        intake.stopperClose();
        intake.stopIntake();
        shooter.stopShooter();
    }

    /** Must run every loop, otherwise the robot does not move. */
    private void update() {
        follower.update();
        PoseStorage.fieldPose = follower.pose(); // for the TeleOp
        drawer.drawPaths(follower.pose(), path1, path2, path3, path4);
        telemetry.addData("x / y", "%.1f / %.1f", follower.pose().x(), follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("RPM", "%.0f / %.0f", shooter.getVelocityLeft(), shooter.getVelocityRight());
        telemetry.update();
    }
}
