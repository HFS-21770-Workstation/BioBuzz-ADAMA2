package org.firstinspires.ftc.teamcode.Config;
import com.bylazar.configurables.annotations.Configurable;
@Configurable
public class ShooterConfig {

    public static double targetRPM = 1200;

    public static double kP = 0.0024;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 0.000206;

    public static boolean shooterEnabled = true;
}
