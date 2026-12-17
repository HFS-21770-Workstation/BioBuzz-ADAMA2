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
 * RED autonomous, one shot: shoot, collect at the wall, park.
 */
@Configurable
@Autonomous(name = "Auto RED", group = "Autonomous")
public class AutoRed extends LinearOpMode {

    // ===== Settings (can also be changed in Panels) =====
    public static double feedMs = 4000;       // how long balls are fed into the shooter
    public static double pathMaxMs = 7000;    // give up on a path after this
    public static double arriveToleranceIn = 3; // how close counts as arrived
    public static double waitAtWallMs = 1000;  // wait at the collect point
    public static double shootDistanceIn = 44.7; // shot distance if the camera sees nothing (inches)

    // ===== Points: (x, y, heading in degrees) =====
    private final PoseFactory pose = PoseFactory.degrees();

    private final Pose start = pose.of(56, 9, 270);
    private final Pose shot1 = pose.of(56, 14, 270);

    private final Pose wallStart = pose.of(56, 14, 180);
    private final Pose wallControl = pose.of(40, 7, 0);
    private final Pose wall = pose.of(9, 7, 180);

    private final Pose park = pose.of(12, 90, 270);
    private final Pose parkControl1 = pose.of(37.7926, 15.1091, 0);
    private final Pose parkControl2 = pose.of(19.1451, 54.3956, 0);
    private final Pose face180 = pose.of(0, 0, 180); // only the heading is used
    private final Pose face270 = pose.of(0, 0, 270); // only the heading is used

    // ===== Paths =====
    // line = straight. curve = curve (the middle points "pull" it).
    // constant = same heading all the way. linear = turns gradually from one heading to another.
    private final Path path1 = Paths.line(start, shot1).linear(start, shot1);

    private final Path path2 = Paths.curve(wallStart, wallControl, wall).constant(wall);

    // Park: 180 at first, turns to 270 between 20% and 50% of the way
    private final Path path3 = Paths.curve(wall, parkControl1, parkControl2, park).heading(
            Interpolator.piecewise()
                    .until(0.2, Interpolator.linear(face180, face180))
                    .until(0.5, Interpolator.linear(face180, face270))
                    .until(1, Interpolator.linear(face270, face270)));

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
            drawer.drawPaths(start, path1, path2, path3);
            telemetry.addLine("Auto RED ready");
            telemetry.update();
            sleep(100);
        }
        if (isStopRequested()) return;

        // ===== The autonomous: one line per action =====
        drive(path1);              // to the shoot spot
        shoot(shot1);              // shoot the preload

        intake.startIntake();      // collect
        drive(path2);              // to the wall
        waitMs(waitAtWallMs);

        drive(path3);              // park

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
    private void shoot(Pose spot) {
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
        drawer.drawPaths(follower.pose(), path1, path2, path3);
        telemetry.addData("x / y", "%.1f / %.1f", follower.pose().x(), follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("RPM", "%.0f / %.0f", shooter.getVelocityLeft(), shooter.getVelocityRight());
        telemetry.update();
    }
}
