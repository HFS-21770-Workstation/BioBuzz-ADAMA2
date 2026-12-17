package org.firstinspires.ftc.teamcode.OpModes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RobotSystems.Intake;
import org.firstinspires.ftc.teamcode.RobotSystems.Shooter;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * How fast does the shooter get back to speed after a ball?
 *
 * Turn the shooter on, wait until it is at speed, push a ball through (with the
 * intake, or with a stick - never with your fingers), and read how much the RPM
 * dropped and how long it took to come back. Switch between the new and the
 * previous PIDF values to compare.
 *
 * Controls (gamepad1):
 *   Y - shooter on/off,  A - intake on/off,  X - stopper
 *   B - switch NEW / PREVIOUS values
 *   D-pad up/down - target RPM +/- 50,  Back - clear results
 */
@Configurable
@TeleOp(name = "Shooter Recovery Test")
public class ShooterRecoveryTest extends OpMode {

    // From Shooter Auto Tune (can be changed in Panels)
    public static double newKP = 0.0008, newKI = 0, newKD = 0, newKF = 0.000168;
    public static double targetRPM = 1350;

    private Shooter shooter;
    private Intake intake;
    private TelemetryManager panels;

    // The values used before auto tuning, to compare against
    private static final double PREVIOUS_KP = 0.0024, PREVIOUS_KI = 0, PREVIOUS_KD = 0,
            PREVIOUS_KF = 0.000206;

    private double robotKP, robotKI, robotKD, robotKF; // restored on stop
    private boolean useNew = true;
    private boolean isShooter = false, isIntake = false, isStopperOpen = false;

    private boolean wasAtSpeed = false; // the wheels reached the target since the last change
    private boolean inDip = false;
    private double lowest = 0;
    private final ElapsedTime dipTimer = new ElapsedTime();
    private final List<String> results = new ArrayList<>();

    private final Gamepad previous = new Gamepad();

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        robotKP = Shooter.kP;
        robotKI = Shooter.kI;
        robotKD = Shooter.kD;
        robotKF = Shooter.kF;
    }

    @Override
    public void loop() {
        Gamepad gp = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);

        // ----- buttons -----
        if (gp.y && !previous.y) {
            isShooter = !isShooter;
            resetDip();
        }
        if (gp.b && !previous.b) {
            useNew = !useNew;
            resetDip();
        }
        if (gp.dpad_up && !previous.dpad_up) {
            targetRPM += 50;
            resetDip();
        }
        if (gp.dpad_down && !previous.dpad_down) {
            targetRPM -= 50;
            resetDip();
        }
        if (gp.a && !previous.a) isIntake = !isIntake;
        if (gp.x && !previous.x) {
            isStopperOpen = !isStopperOpen;
            if (isStopperOpen) intake.stopperOpen(); else intake.stopperClose();
        }
        if (gp.back && !previous.back) results.clear();
        if (isIntake) intake.startIntake(); else intake.stopIntake();

        // ----- shooter -----
        Shooter.kP = useNew ? newKP : PREVIOUS_KP;
        Shooter.kI = useNew ? newKI : PREVIOUS_KI;
        Shooter.kD = useNew ? newKD : PREVIOUS_KD;
        Shooter.kF = useNew ? newKF : PREVIOUS_KF;
        if (isShooter) shooter.setRPM(targetRPM); else shooter.stopShooter();

        // ----- measure the drop and the recovery -----
        double left = shooter.getVelocityLeft();
        double right = shooter.getVelocityRight();
        double slowest = Math.min(left, right);
        boolean atSpeed = isShooter && shooter.isAtSpeed(targetRPM, 3);

        if (!inDip && wasAtSpeed && slowest < targetRPM * 0.95) { // a ball hit the wheels
            inDip = true;
            lowest = slowest;
            dipTimer.reset();
        }
        if (inDip) {
            lowest = Math.min(lowest, slowest);
            if (atSpeed) {
                inDip = false;
                results.add(String.format(Locale.US, "%s: dropped %.0f RPM, back after %.2f s",
                        useNew ? "NEW" : "PREVIOUS", targetRPM - lowest, dipTimer.seconds()));
                gamepad1.rumble(0.3, 0.3, 100);
            }
        }
        if (atSpeed) wasAtSpeed = true;

        // ----- screen (numbers can be plotted in the Panels graph) -----
        panels.addData("Target RPM", isShooter ? targetRPM : 0);
        panels.addData("Left RPM", left);
        panels.addData("Right RPM", right);
        panels.addData("Values", useNew ? "NEW" : "PREVIOUS");
        panels.addData("State", !isShooter ? "off (Y)" : inDip ? "recovering"
                : atSpeed ? "READY - push a ball" : "spinning up");
        for (int i = Math.max(0, results.size() - 10); i < results.size(); i++) {
            panels.addLine(results.get(i));
        }
        panels.update(telemetry);

        previous.copy(gp);
    }

    private void resetDip() {
        wasAtSpeed = false;
        inDip = false;
    }

    @Override
    public void stop() {
        // Put the robot's own values back
        Shooter.kP = robotKP;
        Shooter.kI = robotKI;
        Shooter.kD = robotKD;
        Shooter.kF = robotKF;
        shooter.stopShooter();
        intake.stopIntake();
    }
}
