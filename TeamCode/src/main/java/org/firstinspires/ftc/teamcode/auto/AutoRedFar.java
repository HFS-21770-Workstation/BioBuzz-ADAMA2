package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Config.CameraCalibrationStore;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.HiveTarget;
import org.firstinspires.ftc.teamcode.RobotSystems.Intake;
import org.firstinspires.ftc.teamcode.RobotSystems.Shooter;
import org.firstinspires.ftc.teamcode.Util.FieldDrawer;
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.Util.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * RED autonomous from the FAR side: drive up, wait until the CELL in front of
 * the robot is up (the HIVE tipped), shoot, park.
 */
@Configurable
@Autonomous(name = "Auto RED far side", group = "Autonomous", preselectTeleOp = "BioBuzz TeleOp (Auto-Aim)")
public class AutoRedFar extends LinearOpMode {


    // ===== Settings (can also be changed in Panels) =====
    public static double feedMs = 4000;       // how long balls are fed into the shooter
    public static double pathMaxMs = 7000;    // give up on a path after this
    public static double arriveToleranceIn = 3; // how close counts as arrived
    public static double hiveUpMinIn = 41;    // tag height above this = the CELL is up
    public static double hiveStableMs = 500;  // it must stay up this long before shooting
    public static double parkAtMs = 28000;    // time since START: stop waiting / shooting and go park
    public static double shootDistanceIn = 42.6; // shot distance if the camera sees nothing (inches)

    // ===== Points: (x, y, heading in degrees) =====
    private final PoseFactory pose = PoseFactory.degrees();

    private final Pose start = pose.of(60, 133, 90);
    private final Pose shot = pose.of(60, 128, 90);

    private final Pose parkStart = pose.of(60, 128, 0);
    private final Pose park = pose.of(11.7444, 121.6636, 0);

    // ===== Paths =====
    // line = straight. constant = same heading all the way.
    private final Path path1 = Paths.line(start, shot).linear(start, shot);

    private final Path path2 = Paths.line(parkStart, park).constant(park);

    private Follower follower;   // driving (Pedro)
    private Intake intake;
    private Shooter shooter;
    private AprilTagSystem camera;
    private FieldDrawer drawer;  // field drawing in Panels
    private final ElapsedTime autoTimer = new ElapsedTime(); // time since START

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
            drawer.drawPaths(start, path1, path2);
            telemetry.addLine("Auto RED far side ready");
            telemetry.update();
            sleep(100);
        }
        if (isStopRequested()) return;
        autoTimer.reset();

        // ===== The autonomous: one line per action =====
        drive(path1);              // to the shoot spot
        shoot(shot);               // waits for the HIVE first

        drive(path2);              // park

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

    /** Hold the point and heading, spin up, wait for the HIVE, and shoot. */
    private void shoot(Pose spot) {
        if (!opModeIsActive()) return;

        intake.stopperClose();
        follower.hold(spot);

        double distance = shootDistanceIn;
        double rpm = Shooter.rpmForDistance(distance);
        boolean cameraSaw = false;

        // Step 1: intake and shooter stay off until the far CELL comes up (the HIVE
        // tipped). Then spin up, and open the stopper when at speed and in place.
        boolean tipped = false; // stays true once seen, even if the camera loses the tags
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime upTimer = new ElapsedTime(); // how long the CELL has been up
        while (opModeIsActive()) {
            camera.update();
            HiveTarget target = camera.getCluster(HiveColor.RED, false); // far CELL only
            if (target != null) {
                // first reading is taken as is, later ones are smoothed
                distance = cameraSaw ? distance + 0.3 * (target.distanceIn - distance) : target.distanceIn;
                cameraSaw = true;
            }
            rpm = Shooter.rpmForDistance(distance);
            // No tags or a low CELL restarts the "up" timer
            if (target == null || target.upIn < hiveUpMinIn) upTimer.reset();
            if (upTimer.milliseconds() > hiveStableMs) tipped = true;

            if (tipped) {
                intake.startIntake();
                shooter.setRPM(rpm);
            }
            update();

            // heading error in degrees (-180 to 180)
            double error = spot.heading() - follower.pose().heading();
            error = Math.toDegrees(Math.atan2(Math.sin(error), Math.cos(error)));

            boolean atSpeed = shooter.isAtSpeed(rpm, AutoAimConfig.rpmTolerancePercent);
            boolean atPoint = Math.hypot(spot.x() - follower.pose().x(),
                    spot.y() - follower.pose().y()) < arriveToleranceIn;
            telemetry.addData("CELL height in", target == null ? "no tags" : String.format("%.1f", target.upIn));

            if (atSpeed && atPoint && Math.abs(error) < 3 && tipped) break;

            if (autoTimer.milliseconds() > parkAtMs) { // give up, do not shoot
                intake.stopIntake();
                shooter.stopShooter();
                return;
            }
        }

        // Step 2: open the stopper and feed
        intake.stopperOpen();
        timer.reset();
        while (opModeIsActive() && timer.milliseconds() < feedMs
                && autoTimer.milliseconds() < parkAtMs) { // stop shooting to park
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
        drawer.drawPaths(follower.pose(), path1, path2);
        telemetry.addData("x / y", "%.1f / %.1f", follower.pose().x(), follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("RPM", "%.0f / %.0f", shooter.getVelocityLeft(), shooter.getVelocityRight());
        telemetry.update();
    }
}
