package org.firstinspires.ftc.teamcode.Config;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class AutoAimConfig {

    // Heading lock (Pedro Controller.pid), error in radians.
    // kD damps with the robot's turn rate: raise it if it overshoots.
    public static double headingKP = 2.0;
    public static double headingKD = 0.25;

    // Minimum turn push to beat friction. Ramps in from 0 at the deadband
    // to full at deadband + ksRampDeg, so it doesn't bang left-right.
    public static double headingKS = 0.05;
    public static double ksRampDeg = 4.0;

    // Inside this error the turn is exactly 0 (stops the final hunting)
    public static double aimDeadbandDeg = 0.75;

    // Before localization locks, camera aim is low-pass filtered (0..1, lower = smoother)
    public static double aimCameraSmoothing = 0.3;

    // ---------- Camera help while aiming (on top of the Pedro aim) ----------
    // How fast the correction follows the camera, per frame (0..1)
    public static double aimCameraGain = 0.15;
    // How much of it is applied: 0 = Pedro only, 1 = full camera direction
    public static double aimCameraWeight = 1.0;
    // Ignore frames that disagree with Pedro by more than this
    public static double aimCameraGateDeg = 25;
    // Don't learn while turning faster than this (camera latency)
    public static double aimCameraMaxTurnDegPerSec = 45;
    // Keep the correction this long after losing the tags, then fade it
    public static long aimCameraHoldMs = 1000;

    // Max turn power while aiming (1.0 = full speed)
    public static double maxTurn = 1.0;

    // "AIMED" (rumble) when the aim error is below this
    public static double toleranceDeg = 2.0;

    // Which way the shooter fires relative to Pedro's forward, degrees.
    // 180 = shoots out of the robot's back (same side as the Limelight).
    public static double shooterAngleDeg = 180.0;

    // Starting aim offset, degrees. Positive = robot points a bit LEFT of the CELL.
    // Changed live in the TeleOp with D-pad left/right.
    public static double txOffsetDeg = 0.0;
    public static double aimOffsetStepDeg = 1.0;

    // ---------- Limelight position on the robot ----------
    // Measured from the robot CENTER (Pedro's pose point), inches.
    public static double camForwardIn = 0.0;
    public static double camLeftIn = 0.0;   // negative = camera is on the right
    public static double camUpIn = 10.0;    // lens height above the floor
    public static double camPitchDeg = 20.0; // tilted up = positive
    public static double camYawDeg = 0.0;    // turned left = positive
    // Distance scale correction (tag size / lens). Set by auto-calibration.
    public static double camScale = 1.0;
    // Safety switch if left/right comes out mirrored in calibration
    public static boolean invertCamX = false;
    // The camera values above are overwritten at init by the saved
    // auto-calibration (Limelight Auto Calibration OpMode), if one exists.
    public static boolean loadSavedCameraCalibration = true;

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
    // Added to the heading computed from the tag row (fix if field frame is rotated)
    public static double tagHeadingOffsetDeg = 0.0;

    // ---------- Calibration OpMode: robot placed at a measured pose ----------
    public static double calibX = 72, calibY = 24, calibHeadingDeg = 90;

    // ---------- Start pose ----------
    // Pedro starts at (startX, startY, startHeadingDeg) = (0, 0, 90):
    //   robot CENTER on the field center, Pedro "forward" pointing away from
    //   the audience (shooter/camera side toward the audience). 90 deg keeps
    //   x/y aligned with the field (x to the right as seen from the audience,
    //   y away from it). So Pedro (0, 0) = field center.
    public static double startX = 0, startY = 0, startHeadingDeg = 90;
    // Where the robot center is at the start, in field coordinates
    // (inches from the red/audience corner). Field center = 72, 72.
    // For a corner start use half the robot width / length instead.
    public static double startSpotFieldX = 72, startSpotFieldY = 72;

    // ---------- Relocalization: camera corrects Pedro's x/y ----------
    public static boolean relocalize = true;
    // Pedro/Pinpoint is the main source; each NEW camera frame only nudges it.
    // Per-frame pull toward the camera estimate (0..1). ~0.05-0.1 is smooth.
    public static double relocGain = 0.08;
    // Ignore camera estimates farther than this from odometry (outliers)
    public static double relocGateIn = 12;
    // First lock: need this many frames in a row that agree within spread
    public static int relocInitFrames = 5;
    public static double relocInitSpreadIn = 6;
    // This many rejected frames in a row -> odometry is probably off, re-lock
    public static int relocResetFrames = 25;
    public static int relocMinTags = 1;
    public static double relocMaxDistIn = 110;
    // Skip corrections while moving/turning fast (camera frame is ~30-50ms old)
    public static double relocMaxTurnDegPerSec = 90;
    public static double relocMaxSpeedInPerSec = 40;
    // B button: frames averaged to set x, y AND heading from the camera
    public static int snapFrames = 10;

    // When the camera loses the CELL, aim at its field position via Pinpoint
    public static boolean odometryFallback = true;

    // true = RPM from the distance table below, false = always shooterRPM
    public static boolean rpmByDistance = true;
    // Distance to the CELL (inches) -> RPM. Measured with Shot Tuning (41-58 in).
    public static double shotDist1 = 41.5, shotRpm1 = 1425;
    public static double shotDist2 = 44.0, shotRpm2 = 1350;
    public static double shotDist3 = 48.0, shotRpm3 = 1300;
    public static double shotDist4 = 58.0, shotRpm4 = 1300;
    // The curve's result is never outside these
    public static double shotMinRPM = 1000, shotMaxRPM = 1800;

    // Used when no distance is known yet (or rpmByDistance = false)
    public static double shooterRPM = 1300;
    // D-pad up adds this much each press
    public static double rpmStep = 100;

    // Both wheels within this percent of target RPM counts as "at speed"
    public static double rpmTolerancePercent = 3.0;

    // Rumble length when the shooter reaches speed
    public static int atSpeedRumbleMs = 2000;

    // Rumble strength 0..1 (1 = full)
    public static double atSpeedRumblePower = 0.5;
}
