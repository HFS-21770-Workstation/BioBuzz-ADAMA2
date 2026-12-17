package org.firstinspires.ftc.teamcode.OpModes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RobotSystems.Shooter;

/**
 * Finds the shooter's kF, kP, kD and kI by itself. Takes a few minutes; only
 * the flywheels move. No balls, stopper closed, full battery.
 *
 *   1. kF: runs at fixed powers and measures the speed. kF = power / RPM.
 *   2. kP, then kD, then kI: tries several values of each, from a standstill up to
 *      TEST_RPM, and keeps the best one (0 is one of the options for kD and kI).
 *
 * The result is only PRINTED on the telemetry screen, next to the previous
 * values. Nothing changes: to use the new values, copy them into Shooter.java.
 */
@TeleOp(name = "Shooter Auto Tune (PIDF)")
public class ShooterAutoTune extends LinearOpMode {

    private static final double[] TEST_POWERS = {0.22, 0.27, 0.32, 0.37};
    private static final double[] TEST_KPS = {0.0004, 0.0006, 0.0008, 0.0016, 0.0024};
    // kD and kI here are "per loop" (see PIDFController), so they are small
    private static final double[] TEST_KDS = {0, 0.0005, 0.001, 0.002, 0.004};
    private static final double[] TEST_KIS = {0, 0.0000002, 0.0000005, 0.000001, 0.000002};

    private static final double TEST_RPM = 1350;
    private static final double LOW_RPM = 50;    // every test starts from a standstill
    private static final double TEST_SECONDS = 5;

    private Shooter shooter;
    private String report = "";
    private TelemetryManager panels;
    private double target = 0; // RPM we are aiming for now (0 = no target), for the graph

    @Override
    public void runOpMode() {
        double oldKP = Shooter.kP, oldKI = Shooter.kI, oldKD = Shooter.kD, oldKF = Shooter.kF;
        try {
            tune(String.format("kP = %.6f, kI = %.8f, kD = %.6f, kF = %.6f", oldKP, oldKI, oldKD, oldKF));
        } finally {
            // Always put the previous values back
            Shooter.kP = oldKP;
            Shooter.kI = oldKI;
            Shooter.kD = oldKD;
            Shooter.kF = oldKF;
        }
    }

    private void tune(String previous) {
        shooter = new Shooter(hardwareMap);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetry.addLine("Shooter will spin by itself. Keep clear, no balls.");
        telemetry.addLine("Press START");
        telemetry.update();
        waitForStart();

        // ----- 1. kF -----
        double sumPowerRpm = 0, sumRpmRpm = 0;
        for (double power : TEST_POWERS) {
            ElapsedTime timer = new ElapsedTime();
            double sum = 0;
            int count = 0;
            while (opModeIsActive() && timer.seconds() < 4) {
                shooter.startShootLeft(power);
                shooter.startShootRight(power);
                if (timer.seconds() > 3) { // speed is steady now
                    sum += speed();
                    count++;
                }
                show("Measuring kF, power " + power);
            }
            if (!opModeIsActive()) return;
            double rpm = sum / Math.max(1, count);
            if (rpm < 200) {
                finish("Speed reads " + (int) rpm + " RPM. Check the encoder cables.");
                return;
            }
            sumPowerRpm += power * rpm;
            sumRpmRpm += rpm * rpm;
        }
        double kF = sumPowerRpm / sumRpmRpm; // best line power = kF * rpm
        Shooter.kF = kF;
        Shooter.kI = 0;
        Shooter.kD = 0;

        // ----- 2. kP, then kD, then kI -----
        Shooter.kP = findBest("kP", TEST_KPS);
        Shooter.kD = findBest("kD", TEST_KDS);
        Shooter.kI = findBest("kI", TEST_KIS);
        if (!opModeIsActive()) return;

        String result = String.format("kP = %.6f, kI = %.8f, kD = %.6f, kF = %.6f",
                Shooter.kP, Shooter.kI, Shooter.kD, kF);
        finish("DONE\n\nNEW: " + result + "\nPREVIOUS: " + previous + "\n\n" + report);
    }

    /**
     * Test each value of one gain ("kP", "kD" or "kI") and return the best one.
     * The gains chosen before stay as they are.
     */
    private double findBest(String name, double[] values) {
        double best = values[0], bestScore = Double.MAX_VALUE;
        for (double value : values) {
            if (!opModeIsActive()) break;
            shooter.stopShooter();
            target = 0;
            while (opModeIsActive() && speed() > LOW_RPM) show("Slowing down");
            target = TEST_RPM;

            if (name.equals("kP")) {
                Shooter.kP = value;
                Shooter.kD = 0;
                Shooter.kI = 0;
            } else if (name.equals("kD")) {
                Shooter.kD = value;
            } else {
                Shooter.kI = value;
            }

            ElapsedTime timer = new ElapsedTime();
            double readyAt = TEST_SECONDS, highest = 0, errorSum = 0;
            int count = 0;
            while (opModeIsActive() && timer.seconds() < TEST_SECONDS) {
                shooter.setRPM(TEST_RPM);
                double rpm = speed();
                highest = Math.max(highest, rpm);
                boolean near = Math.abs(rpm - TEST_RPM) < TEST_RPM * 0.03;
                if (!near) readyAt = TEST_SECONDS;                                // left the range
                else if (readyAt == TEST_SECONDS) readyAt = timer.seconds();      // entered it
                if (timer.seconds() > TEST_SECONDS - 1.5) {
                    errorSum += Math.abs(rpm - TEST_RPM);
                    count++;
                }
                show("Testing " + name + " " + value);
            }

            double overshoot = Math.max(0, highest - TEST_RPM);
            double error = errorSum / Math.max(1, count);
            // Lower is better: time to be ready, plus penalties
            double score = readyAt + overshoot / 100 + error / 25;
            report += String.format("%s %.7f: ready %.1fs, over %.0f, error %.0f%n",
                    name, value, readyAt, overshoot, error);
            if (score < bestScore) {
                bestScore = score;
                best = value;
            }
        }
        return best;
    }

    /** Average of both wheels, RPM. */
    private double speed() {
        return (shooter.getVelocityLeft() + shooter.getVelocityRight()) / 2;
    }

    private void show(String step) {
        // Numbers (not text) so the Panels graph can plot them
        panels.addData("Target RPM", target);
        panels.addData("Left RPM", shooter.getVelocityLeft());
        panels.addData("Right RPM", shooter.getVelocityRight());
        panels.addData("Step", step);
        panels.update(telemetry); // Panels and the Driver Station
    }

    /** Stop the wheels and keep the result on screen. */
    private void finish(String text) {
        shooter.stopShooter();
        while (opModeIsActive()) {
            for (String line : text.split("\n")) panels.addLine(line);
            panels.update(telemetry);
            sleep(200);
        }
    }
}
