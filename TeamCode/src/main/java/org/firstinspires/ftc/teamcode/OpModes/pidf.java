
package org.firstinspires.ftc.teamcode.OpModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.bylazar.gamepad.PanelsGamepad;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.Config.ShooterConfig;
import org.firstinspires.ftc.teamcode.RobotSystems.Intake;
import org.firstinspires.ftc.teamcode.RobotSystems.Shooter;

@TeleOp(name = "Shooter Panels Tuning")
public class pidf extends OpMode {

    private Intake intake;
    private Shooter shooter;
    private Follower follower;

    private TelemetryManager panelsTelemetry;

    private boolean isIntake = false;
    private boolean isStoop = false;

    private boolean previousA = false;
    private boolean previousX = false;

    @Override
    public void init() {

        // Initialize robot systems
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);

        // Initialize PedroPathing
        follower = Constants.create(hardwareMap);

        // Initialize Panels
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetry.addLine("Shooter Panels Tuning Ready");
        telemetry.update();
    }

    @Override
    public void loop() {

        // Combined Panels + Driver Hub Gamepad
        Gamepad combined = PanelsGamepad.INSTANCE
                .getFirstManager()
                .asCombinedFTCGamepad(gamepad1);


        // =====================================
        // PEDRO PATHING DRIVE
        // =====================================

// PedroPathing 3 - Mecanum TeleOp Drive

        follower.manual(
                -combined.left_stick_y,
                combined.left_stick_x,
                combined.right_stick_x
        );

        follower.update();


        // =====================================
        // INTAKE - A BUTTON
        // =====================================

        if (combined.a && !previousA) {


            if (!isIntake) {
                intake.startIntake();
            } else {
                intake.stopIntake();
            }

            isIntake = !isIntake;
        }


        // =====================================
        // STOPPER - X BUTTON
        // =====================================

        if (combined.x && !previousX) {

            if (!isStoop) {
                intake.stopperClose();
            } else {
                intake.stopperOpen();
            }

            isStoop = !isStoop;
        }

        previousA = combined.a;
        previousX = combined.x;




        // =====================================
        // SHOOTER PIDF
        // =====================================

        if (ShooterConfig.shooterEnabled) {

            shooter.setVelocityLeft(
                    ShooterConfig.targetRPM,
                    ShooterConfig.kP,
                    ShooterConfig.kI,
                    ShooterConfig.kD,
                    ShooterConfig.kF
            );

            shooter.setVelocityRight(
                    ShooterConfig.targetRPM,
                    ShooterConfig.kP,
                    ShooterConfig.kI,
                    ShooterConfig.kD,
                    ShooterConfig.kF
            );

        } else {
            shooter.stopShooter();
        }


        // =====================================
        // TELEMETRY
        // =====================================

        double target = ShooterConfig.targetRPM;

        double leftRPM = shooter.getVelocityLeft();
        double rightRPM = shooter.getVelocityRight();

        panelsTelemetry.addData("Target RPM", target);
        panelsTelemetry.addData("Left RPM", leftRPM);
        panelsTelemetry.addData("Right RPM", rightRPM);

        panelsTelemetry.addData("Left Error", target - leftRPM);
        panelsTelemetry.addData("Right Error", target - rightRPM);

        panelsTelemetry.addData("Left Power", shooter.getPowerLeft());
        panelsTelemetry.addData("Right Power", shooter.getPowerRight());

        panelsTelemetry.addData(
                "Shooter Enabled",
                ShooterConfig.shooterEnabled
        );

        panelsTelemetry.addData("Intake", isIntake);
        panelsTelemetry.addData("Stopper", isStoop);

        panelsTelemetry.addData("Combined A", combined.a);
        panelsTelemetry.addData("Combined X", combined.x);

        panelsTelemetry.addData(
                "Drive Forward",
                -combined.left_stick_y
        );

        panelsTelemetry.addData(
                "Drive Strafe",
                combined.left_stick_x
        );

        panelsTelemetry.addData(
                "Drive Turn",
                combined.right_stick_x
        );

        panelsTelemetry.update(telemetry);
    }

    @Override
    public void stop() {

        if (shooter != null) {
            shooter.stopShooter();
        }

        if (intake != null) {
            intake.stopIntake();
        }
    }
}
