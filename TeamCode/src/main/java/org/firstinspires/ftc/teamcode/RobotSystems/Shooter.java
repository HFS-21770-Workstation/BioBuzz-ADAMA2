
package org.firstinspires.ftc.teamcode.RobotSystems;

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

    // ---------- Velocity PIDF (output = motor power, error in RPM) ----------
    public static double kP = 0.0024;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 0.000206;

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
