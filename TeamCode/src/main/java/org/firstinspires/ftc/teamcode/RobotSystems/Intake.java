package org.firstinspires.ftc.teamcode.RobotSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Intake {
    DcMotor intakeMotor;

    Servo stopper;

    public Intake(HardwareMap hardwareMap){
        intakeMotor = hardwareMap.dcMotor.get("intakeMotor");
        stopper = hardwareMap.servo.get("stopper");
        stopper.setPosition(0);
    }
    public void startIntake(){
      intakeMotor.setPower(0.6);
    }

    public void stopIntake(){
        intakeMotor.setPower(0);
    }
    public void reversIntake(){
        intakeMotor.setPower(-1);
    }

    /** Lets the balls through to the shooter. */
    public void stopperOpen(){
        stopper.setPosition(0.167);
    }

    /** Blocks the balls (also the position at init). */
    public void stopperClose(){
        stopper.setPosition(0);
    }




}
