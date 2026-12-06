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

    // ---------- Field model (Pedro field coordinates, inches) ----------
    // Manual §9.6 / Fig 9-10, 9-17: HIVE structure at field center,
    // HIVE centers 25.5" apart (red left as seen from the audience),
    // each CELL's tag cluster ~13.4" from the pivot (same in both tip states).
    // Check on the Panels Field tab against the BIOBUZZ image; if the drawn
    // cells are mirrored/rotated vs the picture, fix these numbers.
    public static double redHiveX = 59.25;
    public static double blueHiveX = 84.75;
    public static double hivePivotY = 72;
    public static double cellOffsetIn = 13.4;
    public static boolean audienceIsLowY = true;

    // Start pose. HEADING MUST BE CORRECT (the camera only fixes x/y).
    // x/y can be rough: the first camera sighting snaps them into place.
    public static double startX = 72, startY = 24, startHeadingDeg = 90;

    // ---------- Relocalization: camera corrects Pedro's x/y ----------
    public static boolean relocalize = true;
    // How much each sighting pulls the pose (0..1); first sighting = full snap
    public static double relocBlend = 0.3;
    public static int relocMinTags = 1;
    public static double relocMaxDistIn = 110;
    // Skip corrections while moving/turning fast (camera frame is ~30-50ms old)
    public static double relocMaxTurnDegPerSec = 90;
    public static double relocMaxSpeedInPerSec = 40;
    // Camera distance in front of robot center, inches
    public static double cameraForwardIn = 0.0;

    // When the camera loses the CELL, aim at its field position via Pinpoint
    public static boolean odometryFallback = true;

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
