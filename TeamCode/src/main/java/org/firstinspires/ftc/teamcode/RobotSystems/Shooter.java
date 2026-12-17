
package org.firstinspires.ftc.teamcode.RobotSystems;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Util.calculateShootPower;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Util.PIDFController;

/**
 * Two flywheel motors with velocity PIDF (RPM).
 * The PIDF gains live here and can be tuned live in Panels.
 */
@Configurable
public class Shooter {

    // ===== RPM by distance =====
    // Every Shot Tuning measurement: {distance to the CELL in inches, RPM}.
    // To add one, just add a line; the polynomial is rebuilt from this list.
    // 38.9 and 41.4 were lowered (from 1650 and 1425) after test shots went LONG
    private static final double[][] MEASUREMENTS = {
            {38.9, 1500}, {41.4, 1375}, {43.5, 1350}, {43.8, 1300}, {44.1, 1400},
            {44.3, 1350}, {45.1, 1300}, {45.5, 1300}, {46.3, 1350}, {46.6, 1300},
            {48.0, 1350}, {48.3, 1275}, {49.6, 1300}, {50.9, 1300}, {53.3, 1325},
            {54.1, 1300}, {55.0, 1300}, {58.3, 1300},
    };

    // The polynomial passes exactly through every sample it gets, and the raw
    // measurements are noisy, so it gets 4 samples: the average of each distance
    // group. These are the limits between the groups (inches).
    private static final double[] GROUP_LIMITS = {43.0, 49.0, 54.5};

    private static final calculateShootPower SHOT_CURVE = buildShotCurve();

    private static calculateShootPower buildShotCurve() {
        calculateShootPower.Builder builder = new calculateShootPower.Builder();
        for (int group = 0; group <= GROUP_LIMITS.length; group++) {
            double from = group == 0 ? 0 : GROUP_LIMITS[group - 1];
            double to = group == GROUP_LIMITS.length ? Double.MAX_VALUE : GROUP_LIMITS[group];
            double distanceSum = 0, rpmSum = 0;
            int count = 0;
            for (double[] m : MEASUREMENTS) {
                if (m[0] >= from && m[0] < to) {
                    distanceSum += m[0];
                    rpmSum += m[1];
                    count++;
                }
            }
            builder.addSample(distanceSum / count, rpmSum / count);
        }
        return builder.build();
    }

    /** Shooter RPM for a distance to the CELL (inches). */
    public static double rpmForDistance(double distanceIn) {
        // The polynomial is only good inside the measured distances
        double min = MEASUREMENTS[0][0], max = min;
        for (double[] m : MEASUREMENTS) {
            min = Math.min(min, m[0]);
            max = Math.max(max, m[0]);
        }
        double d = Math.max(min, Math.min(max, distanceIn));
        double rpm = SHOT_CURVE.calculateVelocity(d);
        return Math.max(AutoAimConfig.shotMinRPM, Math.min(AutoAimConfig.shotMaxRPM, rpm));
    }

    /** a0..a3 of RPM = a0 + a1*d + a2*d^2 + a3*d^3 */
    public static double[] shotPolynomial() {
        return SHOT_CURVE.getPolynomial();
    }


    // ---------- Velocity PIDF (output = motor power, error in RPM) ----------
    // From Shooter Auto Tune. Before it: kP = 0.0024, kI = 0, kD = 0, kF = 0.000206
    public static double kP = 0.0008;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 0.000168;

    public DcMotorEx shooterMotorLeft;
    public DcMotorEx shooterMotorRight;

    private final PIDFController pidfControllerLeft;
    private final PIDFController pidfControllerRight;

    private static final double TICKS_PER_REVOLUTION = 28.0;

    public Shooter(HardwareMap hardwareMap) {

        shooterMotorLeft = hardwareMap.get(DcMotorEx.class, "shootLeft");

        shooterMotorRight = hardwareMap.get(DcMotorEx.class, "shootRight");

        shooterMotorLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotorRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        shooterMotorLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotorRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterMotorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        shooterMotorLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotorRight.setDirection(DcMotorSimple.Direction.FORWARD);

        pidfControllerLeft = new PIDFController(kP, kI, kD, kF, 1, 0, false);

        pidfControllerRight = new PIDFController(kP, kI, kD, kF, 1, 0, false);
    }

    /** Run both flywheels at this RPM using the class PIDF gains. Call every loop. */
    public void setRPM(double rpm) {
        pidfControllerLeft.updateValues(kP, kI, kD, kF, 1, 0);
        pidfControllerRight.updateValues(kP, kI, kD, kF, 1, 0);

        startShootLeft(pidfControllerLeft.updateController(rpm, getVelocityLeft()));
        startShootRight(pidfControllerRight.updateController(rpm, getVelocityRight()));
    }

    /** True when both wheels are within tolerancePercent of rpm. */
    public boolean isAtSpeed(double rpm, double tolerancePercent) {
        if (rpm <= 0) return false;
        double allowed = rpm * tolerancePercent / 100.0;
        return Math.abs(rpm - getVelocityLeft()) <= allowed
                && Math.abs(rpm - getVelocityRight()) <= allowed;
    }

    public void startShootLeft(double power) {
        shooterMotorLeft.setPower(power);
    }

    public void startShootRight(double power) {
        shooterMotorRight.setPower(power);
    }

    public double getVelocityLeft() {
        return shooterMotorLeft.getVelocity()
                * 60.0 / TICKS_PER_REVOLUTION;
    }

    public double getVelocityRight() {
        return shooterMotorRight.getVelocity()
                * 60.0 / TICKS_PER_REVOLUTION;
    }

    public double getPowerLeft() {
        return pidfControllerLeft.getOutput();
    }

    public double getPowerRight() {
        return pidfControllerRight.getOutput();
    }

    public void stopShooter() {

        shooterMotorLeft.setPower(0);
        shooterMotorRight.setPower(0);

        pidfControllerLeft.reset();
        pidfControllerRight.reset();
    }
}
