package org.firstinspires.ftc.teamcode.CustomBot.StateMachines;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.TeleOp.StateMachines.BerthaSM.BerthaIntakeSM;

public class CBIntakeSM {
    public enum MotorState{
        IDLE,
        OUTTAKE,
        INTAKE
    }
    private DcMotor intakeMotor;
    private final double intakePower = 1.0;
    private final double outtakePower = -1.0;
    private CBIntakeSM.MotorState currentState = CBIntakeSM.MotorState.IDLE;
    public void init(HardwareMap hardwareMap){
        intakeMotor = hardwareMap.get(DcMotor.class,"intake");

        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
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
                break;
            case OUTTAKE:
                intakeMotor.setPower(outtakePower);
                break;
            case IDLE:
                intakeMotor.setPower(0);
                break;
        }
    }
}
