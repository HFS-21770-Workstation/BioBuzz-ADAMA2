package org.firstinspires.ftc.teamcode.Util;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

/**
 * Field-centric drive helper.
 *
 * Push the left stick "away from the driver" and the robot goes away from the
 * driver, whichever way it faces. Give it the raw stick values and the current
 * robot heading (radians); it returns the robot-relative powers for
 * follower.manual(...).
 *
 * "Forward" = the robot heading that points away from the driver. Set it with
 * setForwardHeading(...) at start, and again with it whenever you want to
 * recalibrate (e.g. a button press).
 */
@Configurable
public class FieldCentricDrive {

    /** Flip these in Panels if a stick direction is reversed. */
    public static boolean flipForward = false;
    public static boolean flipStrafe = true;
    public static boolean flipTurn = true;

    private boolean enabled = true;
    private double forwardHeading = 0; // radians

    public void setForwardHeading(double headingRad) {
        forwardHeading = headingRad;
    }

    public double getForwardHeading() {
        return forwardHeading;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public void toggle() {
        enabled = !enabled;
    }

    /**
     * @param stickForward -left_stick_y style value (+ = push away)
     * @param stickStrafe  left_stick_x (+ = push right)
     * @param stickTurn    right_stick_x (+ = push right)
     */
    public DrivePowers drive(double stickForward, double stickStrafe, double stickTurn,
                             double heading, double maxPower) {
        double forward = stickForward * (flipForward ? -1 : 1) * maxPower;
        double strafe = stickStrafe * (flipStrafe ? 1 : -1) * maxPower;
        double turn = stickTurn * (flipTurn ? 1 : -1) * maxPower;

        DrivePowers powers = new DrivePowers(forward, strafe, turn);
        if (enabled) {
            powers = ManualDrive.fieldCentric(powers, heading, -forwardHeading);
        }
        return powers;
    }
}
