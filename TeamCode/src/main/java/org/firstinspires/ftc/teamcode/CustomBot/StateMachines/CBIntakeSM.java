package org.firstinspires.ftc.teamcode.CustomBot.StateMachines;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class CBIntakeSM {
    public enum MotorState{
        IDLE,
        OUTTAKE,
        INTAKE
    }
    private DcMotor intakeMotor;
    private Servo pollenRestrictor;
    private final double intakePower = 1.0;
    private final double outtakePower = -1.0;
    private CBIntakeSM.MotorState currentState = CBIntakeSM.MotorState.IDLE;
    public void init(HardwareMap hardwareMap){
        intakeMotor = hardwareMap.get(DcMotor.class,"intake");

        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        pollenRestrictor = hardwareMap.get(Servo.class,"pollen_restrictor");
    }

    public CBIntakeSM.MotorState getState(){return currentState;}

    public void setState(CBIntakeSM.MotorState newState){currentState=newState;}

    public void stop(){

        intakeMotor.setPower(0);

        currentState= CBIntakeSM.MotorState.IDLE;
    }

    public void update(){
        switch (currentState){
            case INTAKE:
                intakeMotor.setPower(intakePower);
                pollenRestrictor.setPosition(0.13);
                break;
            case OUTTAKE:
                intakeMotor.setPower(outtakePower);
                pollenRestrictor.setPosition(0.2);
                break;
            case IDLE:
                intakeMotor.setPower(0);
                pollenRestrictor.setPosition(0.2);
                break;
        }
    }
}
