package org.firstinspires.ftc.teamcode.Config;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.Locale;

/** Saves / loads the auto-calibrated Limelight mount on the robot. */
public final class CameraCalibrationStore {

    private CameraCalibrationStore() {}

    public static final File FILE = new File(AppUtil.FIRST_FOLDER, "limelight_calibration.txt");

    public static void save() {
        String text = String.format(Locale.US,
                "camForwardIn=%.4f%ncamLeftIn=%.4f%ncamPitchDeg=%.4f%ncamYawDeg=%.4f%ncamScale=%.5f%n",
                AutoAimConfig.camForwardIn,
                AutoAimConfig.camLeftIn,
                AutoAimConfig.camPitchDeg,
                AutoAimConfig.camYawDeg,
                AutoAimConfig.camScale);
        ReadWriteFile.writeFile(FILE, text);
    }

    /** Applies the saved calibration to AutoAimConfig. Returns false if none. */
    public static boolean load() {
        if (!AutoAimConfig.loadSavedCameraCalibration || !FILE.exists()) return false;
        try {
            for (String line : ReadWriteFile.readFile(FILE).split("\n")) {
                String[] kv = line.trim().split("=");
                if (kv.length != 2) continue;
                double v = Double.parseDouble(kv[1].trim());
                switch (kv[0].trim()) {
                    case "camForwardIn": AutoAimConfig.camForwardIn = v; break;
                    case "camLeftIn": AutoAimConfig.camLeftIn = v; break;
                    case "camPitchDeg": AutoAimConfig.camPitchDeg = v; break;
                    case "camYawDeg": AutoAimConfig.camYawDeg = v; break;
                    case "camScale": AutoAimConfig.camScale = v; break;
                    default: break;
                }
            }
            return true;
        } catch (RuntimeException e) {
            return false;
        }
    }
}
