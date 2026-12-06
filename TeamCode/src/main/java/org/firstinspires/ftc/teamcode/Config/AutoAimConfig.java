package org.firstinspires.ftc.teamcode.Config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class AutoAimConfig {

    // Heading lock (Pedro Controller.pid), error in radians
    public static double headingKP = 3.0;
    public static double headingKD = 0.15;

    // Minimum turn power while outside tolerance (beats drivetrain friction)
    public static double headingKS = 0.08;

    // Max turn power while aiming (1.0 = full speed)
    public static double maxTurn = 1.0;

    // "AIMED" when |tx - txOffset| below this
    public static double toleranceDeg = 2.0;

    // Camera / shooter not centered on robot -> shift aim point
    public static double txOffsetDeg = 0.0;

    // Flip if the robot turns away from the target
    public static boolean invertTx = false;

    // ---------- Odometry fallback (Pedro / Pinpoint, inches) ----------
    // When the camera sees the CELL, its position is saved in odometry
    // coordinates. When the camera loses it, the robot aims at that point.
    public static boolean odometryFallback = true;

    // How much each new camera sighting moves the saved point (0..1)
    public static double hiveBlend = 0.3;

    // Camera distance in front of robot center, inches
    public static double cameraForwardIn = 0.0;

    // Optional: known start pose so the robot can aim at the HIVE
    // before it ever saw a tag. Frame: origin at the field corner on the
    // red/audience side, +x to the right as seen from the audience,
    // +y away from the audience. HIVE structure is at field center.
    public static boolean useFieldStart = false;
    public static double startX = 0, startY = 0, startHeadingDeg = 0;
    // Manual §9.6: HIVE centers 25.5" apart, red on the left
    public static double redHiveX = 59.25, redHiveY = 72;
    public static double blueHiveX = 84.75, blueHiveY = 72;

    // false = shooter runs at fixed fallbackRPM (testing aim only)
    public static boolean autoRPMEnabled = false;

    // Shooter RPM vs horizontal distance (cm). Fill with measured values.
    public static double d1 = 100, rpm1 = 1000;
    public static double d2 = 150, rpm2 = 1100;
    public static double d3 = 200, rpm3 = 1200;
    public static double d4 = 250, rpm4 = 1300;
    public static double d5 = 300, rpm5 = 1400;

    public static double minRPM = 800;
    public static double maxRPM = 2000;
    public static double fallbackRPM = 1200;

    // Both wheels within this percent of target RPM counts as "at speed"
    public static double rpmTolerancePercent = 3.0;

    // Rumble length when the shooter reaches speed
    public static int atSpeedRumbleMs = 2000;

    // Rumble strength 0..1 (1 = full)
    public static double atSpeedRumblePower = 0.5;
}
