package org.firstinspires.ftc.teamcode.OpModes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Config.AutoAimConfig;
import org.firstinspires.ftc.teamcode.Config.CameraCalibrationStore;
import org.firstinspires.ftc.teamcode.RobotSystems.AprilTagSystem;
import org.firstinspires.ftc.teamcode.Util.HiveColor;
import org.firstinspires.ftc.teamcode.Util.calculateShootPower;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Finds where the Limelight sits on the robot, without a tape measure.
 *
 * Put the robot ~1-2 m from the HIVE, facing a CELL so at least 2 tags are
 * visible, with ~30" of free space behind it. Press START and don't touch it.
 *
 * 1. Spin in place in steps (-40..+40 deg). The robot center doesn't move, so
 *    the CELL must stay at one field point; how the camera's estimate wobbles
 *    gives the camera's forward/left offset and yaw.
 * 2. Drive straight back in steps (Pinpoint measures exactly how far). How
 *    the camera distance changes gives the pitch and a distance scale.
 * 3. Least squares over all samples, result saved on the robot and loaded
 *    automatically by the TeleOp.
 */
@TeleOp(name = "Limelight Auto Calibration")
public class LimelightAutoCalibration extends OpMode {

    private Follower follower;
    private AprilTagSystem aprilTag;
    private TelemetryManager panels;

    // Waypoints: {0 = rotate to angle (deg, relative), 1 = drive (in, + forward)}
    private static final double[][] PLAN = {
            {0, 0}, {0, -40}, {0, -30}, {0, -20}, {0, -10}, {0, 0},
            {0, 10}, {0, 20}, {0, 30}, {0, 40}, {0, 0},
            {1, -8}, {1, -16}, {1, -24}
    };
    private static final int FRAMES_PER_STOP = 5;

    private enum State { FIND_CELL, MOVE, SETTLE, COLLECT, SOLVE, DONE, FAILED }
    private State state = State.FIND_CELL;
    private int step = 0;
    private long stateStart;
    private long lastFrame = -1;
    private int framesThisStop = 0;

    private double startX, startY, startH;
    private HiveColor cellColor;
    private boolean cellAudience;

    /** One per visible tag: {robotX, robotY, robotHeading, tagId, camX, camY, camZ} */
    private final List<double[]> samples = new ArrayList<>();

    private String result = "";

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        aprilTag = new AprilTagSystem(hardwareMap);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Face a CELL from 1-2 m, 2+ tags visible, ~30\" free behind.");
        telemetry.addLine("Press START and don't touch the robot.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(new Pose(0, 0, 0));
        enter(State.FIND_CELL);
    }

    @Override
    public void loop() {
        follower.update();
        aprilTag.update();
        Pose p = follower.pose();

        switch (state) {
            case FIND_CELL: {
                follower.manual(0, 0, 0);
                if (pickCell()) {
                    startX = p.x();
                    startY = p.y();
                    startH = p.heading();
                    step = 0;
                    enter(State.MOVE);
                } else if (elapsedMs() > 3000) {
                    fail("No cluster with 2+ tags in view. Point the camera at a CELL.");
                }
                break;
            }
            case MOVE: {
                // Safety: never wander off (plan only needs ~24" of travel)
                if (Math.hypot(p.x() - startX, p.y() - startY) > 36) {
                    follower.manual(0, 0, 0);
                    fail("Robot moved more than 36\" from the start - stopped for safety.");
                    break;
                }
                double[] wp = PLAN[step];
                boolean arrived;
                if (wp[0] == 0) {
                    arrived = rotateTo(startH + Math.toRadians(wp[1]), p);
                } else {
                    arrived = driveTo(wp[1], p);
                }
                if (arrived) enter(State.SETTLE);
                else if (elapsedMs() > 4000) enter(State.SETTLE); // don't get stuck
                break;
            }
            case SETTLE: {
                follower.manual(0, 0, 0);
                if (elapsedMs() > 400) {
                    framesThisStop = 0;
                    enter(State.COLLECT);
                }
                break;
            }
            case COLLECT: {
                follower.manual(0, 0, 0);
                long f = aprilTag.frameId();
                if (f != lastFrame) {
                    lastFrame = f;
                    List<double[]> tags = aprilTag.rawTags(cellColor, cellAudience);
                    for (double[] t : tags) {
                        samples.add(new double[]{p.x(), p.y(), p.heading(), t[0], t[1], t[2], t[3]});
                    }
                    if (!tags.isEmpty()) framesThisStop++;
                }
                if (framesThisStop >= FRAMES_PER_STOP || elapsedMs() > 1500) {
                    step++;
                    enter(step >= PLAN.length ? State.SOLVE : State.MOVE);
                }
                break;
            }
            case SOLVE: {
                follower.manual(0, 0, 0);
                solve();
                break;
            }
            default:
                follower.manual(0, 0, 0);
                break;
        }

        panels.addData("State", state + (state == State.MOVE || state == State.COLLECT
                ? " " + (step + 1) + "/" + PLAN.length : ""));
        panels.addData("Samples", samples.size());
        if (cellColor != null) {
            panels.addData("Cell", cellColor + (cellAudience ? " audience" : " far"));
        }
        if (!result.isEmpty()) {
            for (String line : result.split("\n")) panels.addLine(line);
        }
        panels.update(telemetry);
    }

    // ---------- motion ----------

    // Pedro's own heading lock, so the turn direction is always right
    private final PIDController turnPid = new PIDController(1.5, 0, 0.1);

    private double headingTurn(double target, double fwd, double strafe, double max) {
        double t = ManualDrive.headingLock(follower, turnPid,
                new DrivePowers(fwd, strafe, 0), target).turn();
        if (Math.abs(t) > 1e-6 && Math.abs(t) < 0.08) t = Math.signum(t) * 0.08;
        return clamp(t, -max, max);
    }

    private boolean rotateTo(double target, Pose p) {
        double err = AprilTagSystem.wrap(target - p.heading());
        if (Math.abs(Math.toDegrees(err)) < 2.0) {
            follower.manual(0, 0, 0);
            turnPid.reset();
            return true;
        }
        follower.manual(0, 0, headingTurn(target, 0, 0, 0.3));
        return false;
    }

    /** Drive along the start heading to (start + d inches), holding the heading. */
    private boolean driveTo(double d, Pose p) {
        double tx = startX + d * Math.cos(startH);
        double ty = startY + d * Math.sin(startH);
        double h = p.heading();
        double eFwd = (tx - p.x()) * Math.cos(h) + (ty - p.y()) * Math.sin(h);
        if (Math.abs(eFwd) < 0.6) {
            follower.manual(0, 0, 0);
            return true;
        }
        double fwd = clamp(0.06 * eFwd, -0.3, 0.3);
        if (Math.abs(fwd) < 0.1) fwd = Math.signum(eFwd) * 0.1;
        // No strafing (sign not verified); exact spot doesn't matter, Pinpoint measures it
        follower.manual(fwd, 0, headingTurn(startH, fwd, 0, 0.2));
        return false;
    }

    // ---------- solving ----------

    private void solve() {
        if (samples.size() < 30) {
            fail("Only " + samples.size() + " tag samples. Keep the CELL in view during the spin.");
            return;
        }
        double minH = Double.MAX_VALUE, maxH = -Double.MAX_VALUE;
        for (double[] s : samples) {
            double rel = Math.toDegrees(AprilTagSystem.wrap(s[2] - startH));
            minH = Math.min(minH, rel);
            maxH = Math.max(maxH, rel);
        }
        if (maxH - minH < 30) {
            fail(String.format(Locale.US,
                    "Tags only seen over %.0f deg of rotation (need 30+). Move closer / center the CELL.",
                    maxH - minH));
            return;
        }

        boolean[] use = new boolean[samples.size()];
        java.util.Arrays.fill(use, true);

        Fit fit = searchPitch(use);
        if (fit == null) {
            fail("Solver failed (singular). Try again from a different spot.");
            return;
        }

        // One outlier pass: drop samples far from the fit, solve again
        double cut = Math.max(2.0, 3.0 * fit.rms);
        int dropped = 0;
        for (int i = 0; i < samples.size(); i++) {
            if (fit.residual[i] > cut) {
                use[i] = false;
                dropped++;
            }
        }
        if (dropped > 0) {
            Fit refit = searchPitch(use);
            if (refit != null) fit = refit;
        }

        double a = fit.u[0], b = fit.u[1], pc = fit.u[2], qs = fit.u[3];
        double yaw = Math.toDegrees(Math.atan2(qs, pc));
        double scale = Math.hypot(pc, qs);

        AutoAimConfig.camForwardIn = a;
        AutoAimConfig.camLeftIn = b;
        AutoAimConfig.camYawDeg = yaw;
        AutoAimConfig.camPitchDeg = fit.pitchDeg;
        AutoAimConfig.camScale = scale;
        CameraCalibrationStore.save();

        StringBuilder sb = new StringBuilder();
        sb.append(String.format(Locale.US, "camForwardIn = %.2f in%n", a));
        sb.append(String.format(Locale.US, "camLeftIn    = %.2f in%n", b));
        sb.append(String.format(Locale.US, "camPitchDeg  = %.2f deg%n", fit.pitchDeg));
        sb.append(String.format(Locale.US, "camYawDeg    = %.2f deg%n", yaw));
        sb.append(String.format(Locale.US, "camScale     = %.3f%n", scale));
        sb.append(String.format(Locale.US, "fit error    = %.2f in (good < 1.5)%n", fit.rms));
        sb.append(String.format(Locale.US, "samples      = %d used, %d outliers dropped%n",
                samples.size() - dropped, dropped));
        sb.append("Saved: ").append(CameraCalibrationStore.FILE.getAbsolutePath());
        if (scale < 0.85 || scale > 1.15) {
            sb.append("\nWARNING: scale far from 1 - check the tag size in the Limelight pipeline (82.55 mm).");
        }
        if (fit.rms > 2.5) {
            sb.append("\nWARNING: fit error is high - run again, robot must not slip.");
        }
        result = sb.toString();
        state = State.DONE;
    }

    private static class Fit {
        double pitchDeg, rms;
        /** rms + height consistency; what the pitch search minimizes. */
        double score;
        double[] u;          // [a, b, p, q, P1x, P1y, P2x, P2y, ...]
        double[] residual;   // per sample, inches
    }

    /** Coarse then fine search over pitch; the rest is linear least squares. */
    private Fit searchPitch(boolean[] use) {
        Fit best = null;
        for (double ph = -10; ph <= 60; ph += 0.25) {
            Fit f = solveForPitch(ph, use);
            if (f != null && (best == null || f.score < best.score)) best = f;
        }
        if (best == null) return null;
        double center = best.pitchDeg;
        for (double ph = center - 0.25; ph <= center + 0.25; ph += 0.02) {
            Fit f = solveForPitch(ph, use);
            if (f != null && f.score < best.score) best = f;
        }
        return best;
    }

    /**
     * Each tag is its own fixed field point P_id (so seeing a different subset
     * of the 4 tags doesn't bias anything).
     * Unknowns u = [a, b, p, q, P_id...]: camera offset (a fwd, b left),
     * p,q = scale*cos/sin(yaw).
     * For each sample: P_id = robot + R(theta) * ((a,b) + [[p,-q],[q,p]] * (f1, l)).
     */
    private Fit solveForPitch(double pitchDeg, boolean[] use) {
        double ph = Math.toRadians(pitchDeg);
        double cp = Math.cos(ph), sp = Math.sin(ph);

        // Map tag id -> unknown index
        java.util.Map<Integer, Integer> idx = new java.util.HashMap<>();
        for (int i = 0; i < samples.size(); i++) {
            if (!use[i]) continue;
            int id = (int) samples.get(i)[3];
            if (!idx.containsKey(id)) idx.put(id, 4 + 2 * idx.size());
        }
        int n = 4 + 2 * idx.size();
        double[][] ata = new double[n][n];
        double[] atb = new double[n];
        double[][] rowsX = new double[samples.size()][];
        double[][] rowsY = new double[samples.size()][];

        for (int i = 0; i < samples.size(); i++) {
            double[] s = samples.get(i);
            int k = idx.containsKey((int) s[3]) ? idx.get((int) s[3]) : -1;
            if (k < 0) continue;
            double x = s[0], y = s[1], th = s[2];
            double cx = s[4], cy = s[5], cz = s[6];
            double f1 = cz * cp + cy * sp;   // u = -cy
            double l = -cx;
            double c = Math.cos(th), sn = Math.sin(th);

            double[] rx = new double[n];
            double[] ry = new double[n];
            rx[0] = c;  rx[1] = -sn; rx[2] = c * f1 - sn * l;  rx[3] = -c * l - sn * f1;  rx[k] = -1;
            ry[0] = sn; ry[1] = c;   ry[2] = sn * f1 + c * l;  ry[3] = -sn * l + c * f1;  ry[k + 1] = -1;
            rowsX[i] = rx;
            rowsY[i] = ry;
            if (!use[i]) continue;
            for (int r = 0; r < n; r++) {
                atb[r] += rx[r] * -x + ry[r] * -y;
                for (int q = 0; q < n; q++) ata[r][q] += rx[r] * rx[q] + ry[r] * ry[q];
            }
        }

        double[][] aug = new double[n][n + 1];
        for (int i = 0; i < n; i++) {
            System.arraycopy(ata[i], 0, aug[i], 0, n);
            aug[i][n] = atb[i];
        }
        double[][] red = calculateShootPower.diagonalizationMatrix(aug);
        double[] u = new double[n];
        for (int i = 0; i < n; i++) {
            if (Math.abs(red[i][i] - 1.0) > 1e-6) return null; // singular
            u[i] = red[i][n];
        }

        Fit fit = new Fit();
        fit.pitchDeg = pitchDeg;
        fit.u = u;
        fit.residual = new double[samples.size()];
        double sse = 0;
        int used = 0;
        for (int i = 0; i < samples.size(); i++) {
            if (rowsX[i] == null) { fit.residual[i] = Double.MAX_VALUE; continue; }
            double ex = samples.get(i)[0], ey = samples.get(i)[1];
            for (int r = 0; r < n; r++) {
                ex += rowsX[i][r] * u[r];
                ey += rowsY[i][r] * u[r];
            }
            fit.residual[i] = Math.hypot(ex, ey);
            if (use[i]) {
                sse += ex * ex + ey * ey;
                used++;
            }
        }
        fit.rms = Math.sqrt(sse / Math.max(1, used));

        // A tag never changes height. With the right pitch, its camera-level
        // height (before scale) is the same in every sample, near or far.
        // This pins the pitch, which otherwise trades off with camForwardIn.
        java.util.Map<Integer, double[]> h = new java.util.HashMap<>(); // id -> {sum, sumSq, n}
        for (int i = 0; i < samples.size(); i++) {
            if (!use[i] || rowsX[i] == null) continue;
            double[] s = samples.get(i);
            double v = s[6] * sp - s[5] * cp;
            double[] acc = h.get((int) s[3]);
            if (acc == null) { acc = new double[3]; h.put((int) s[3], acc); }
            acc[0] += v; acc[1] += v * v; acc[2]++;
        }
        double hv = 0, hn = 0;
        for (double[] acc : h.values()) {
            hv += acc[1] - acc[0] * acc[0] / acc[2];
            hn += acc[2];
        }
        fit.score = Math.sqrt(sse / Math.max(1, used) + hv / Math.max(1, hn));
        return fit;
    }

    // ---------- helpers ----------

    /** Lock onto the visible cluster with the most tags (any color). */
    private boolean pickCell() {
        int bestN = 1;
        for (HiveColor c : HiveColor.values()) {
            for (boolean aud : new boolean[]{true, false}) {
                double[] raw = aprilTag.rawCluster(c, aud, 2);
                if (raw != null && raw[3] > bestN) {
                    bestN = (int) raw[3];
                    cellColor = c;
                    cellAudience = aud;
                }
            }
        }
        return bestN >= 2;
    }

    private void enter(State s) {
        state = s;
        stateStart = System.nanoTime();
    }

    private long elapsedMs() {
        return (System.nanoTime() - stateStart) / 1_000_000L;
    }

    private void fail(String why) {
        result = "FAILED: " + why;
        state = State.FAILED;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
