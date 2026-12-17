package org.firstinspires.ftc.teamcode.RobotSystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.CellChoice;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem.HiveTarget;
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.Util.ShotDistance;

/**
 * Ivy commands for the robot (https://pedropathing.com/docs/ivy).
 *
 * How to use in an OpMode:
 *   init():   commands = new Comands(shooter, autoAim, intake, follower, localizer, aprilTag);
 *   start():  commands.start(HiveColor.RED, startPose);
 *   loop():   if (gamepad1.a && !previous.a) commands.collect().schedule();
 *             commands.update();   // must be called every loop
 *
 * A running command is stopped with command.cancel(). To cancel it later, keep it
 * in a variable: Command shoot = commands.shoot(); shoot.schedule(); ... shoot.cancel();
 *
 * Commands that use the same part replace each other: the new one cancels the old one.
 */
public class Comands {
    Shooter shooter;
    AutoAim autoAim;
    Intake intake;
    Follower follower;
    HiveLocalizer localizer;
    AprilTagSystem aprilTag;

    private HiveColor alliance = HiveColor.RED;
    private final ShotDistance shotDistance = new ShotDistance();
    private double targetRPM = AutoAimConfig.shooterRPM;
    private double rpmOffset = 0;       // driver correction, added to the RPM
    private double aimOffsetDeg = 0;    // driver correction, added to the aim
    private boolean snapRequested = false;
    private CellChoice cellChoice = CellChoice.AUTO;
    private double stickForward = 0, stickStrafe = 0; // driving while aiming

    public Comands(Shooter shooter, AutoAim autoAim, Intake intake,
                   Follower follower, HiveLocalizer localizer, AprilTagSystem aprilTag){
        this.shooter = shooter;
        this.intake = intake;
        this.autoAim = autoAim;
        this.follower = follower;
        this.localizer = localizer;
        this.aprilTag = aprilTag;
    }

    /** Call once when the OpMode starts. */
    public void start(HiveColor alliance, Pose startPose) {
        this.alliance = alliance;
        Scheduler.reset(); // drop commands left over from the previous OpMode
        localizer.reset(startPose);
        autoAim.reset(alliance);
    }

    /** Camera, position, aim and the running commands. Call every loop. */
    public void update() {
        aprilTag.update();
        HiveTarget target = aprilTag.getCell(alliance, cellChoice);

        double cellY = target != null ? HiveField.cellY(target.audienceSide) : 0;
        localizer.update(target, HiveField.cellX(alliance), cellY, snapRequested);
        snapRequested = false;
        Pose pose = localizer.getPose();

        autoAim.update(target, alliance, pose, localizer.isLocked(),
                AutoAimConfig.txOffsetDeg + aimOffsetDeg, follower.velocity().omega);

        // RPM for the robot's distance from the CELL
        Double distance = shotDistance.update(target, autoAim, pose);
        targetRPM = AutoAimConfig.rpmByDistance && distance != null
                ? Shooter.rpmForDistance(distance)
                : AutoAimConfig.shooterRPM;
        targetRPM = Math.max(0, targetRPM + rpmOffset);

        Scheduler.execute();
        follower.update();
        localizer.recordPose();
    }

    // ==================== Commands ====================

    /**
     * Shooter at the RPM for the current distance, and the intake running.
     * Runs until cancelled. It does not open the stopper (see openStopper).
     */
    public Command shoot() {
        return Command.build()
                .setStart(() -> intake.startIntake())
                .setExecute(() -> shooter.setRPM(targetRPM))
                .setEnd(endCondition -> {
                    shooter.stopShooter();
                    intake.stopIntake();
                    intake.stopperClose();
                })
                .requiring(shooter, intake.intakeMotor);
    }

    /**
     * Keeps the shooter facing the CELL until cancelled. It only controls the
     * turning; the robot keeps driving with the values from setSticks.
     * If the robot is pushed, it turns back toward the CELL.
     */
    public Command aim() {
        return Command.build()
                .setExecute(() -> {
                    Double turn = autoAim.turn(true, follower, localizer, localizer.getPose(), stickForward, stickStrafe);
                    follower.manual(stickForward, stickStrafe, turn != null ? turn : 0);
                })
                .setEnd(endCondition -> {
                    autoAim.turn(false, follower, localizer, localizer.getPose(), 0, 0);
                    follower.manual(0, 0, 0);
                })
                .requiring(follower);
    }

    /** Opens the stopper (lets the balls into the shooter) and finishes right away. */
    public Command openStopper() {
        return instant(() -> intake.stopperOpen())
                .requiring(intake.stopper);
    }

    /** Collecting: stopper closed, intake running. Runs until cancelled. */
    public Command collect() {
        return Command.build()
                .setStart(() -> {
                    intake.stopperClose();
                    intake.startIntake();
                })
                .setEnd(endCondition -> intake.stopIntake())
                .requiring(intake.intakeMotor, intake.stopper);
    }

    /** Intake backwards. Runs until cancelled. */
    public Command reverseIntake() {
        return Command.build()
                .setStart(() -> intake.reversIntake())
                .setEnd(endCondition -> intake.stopIntake())
                .requiring(intake.intakeMotor);
    }

    // ==================== Driver input ====================

    /** The driver's forward / strafe, used while aim() is running. */
    public void setSticks(double forward, double strafe) {
        stickForward = forward;
        stickStrafe = strafe;
    }

    public void changeRPM(double change) { rpmOffset += change; }

    public void changeAim(double changeDeg) { aimOffsetDeg += changeDeg; }

    public void resetAim() { aimOffsetDeg = 0; }

    /** Which CELL to lock: auto / audience / far. */
    public void cycleCell() {
        cellChoice = cellChoice == CellChoice.AUTO ? CellChoice.AUDIENCE
                : cellChoice == CellChoice.AUDIENCE ? CellChoice.FAR : CellChoice.AUTO;
    }

    public CellChoice getCellChoice() { return cellChoice; }

    /** Set the position from the camera (hold the robot still). */
    public void snapPosition() { snapRequested = true; }

    // ==================== Info ====================

    public double getTargetRPM() { return targetRPM; }

    public double getRpmOffset() { return rpmOffset; }

    public double getAimOffsetDeg() { return aimOffsetDeg; }

    /** True when the shooter is fast enough to open the stopper. */
    public boolean isAtSpeed() {
        return shooter.isAtSpeed(targetRPM, AutoAimConfig.rpmTolerancePercent);
    }
}
