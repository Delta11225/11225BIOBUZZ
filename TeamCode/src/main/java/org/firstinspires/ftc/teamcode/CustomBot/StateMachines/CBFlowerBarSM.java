package org.firstinspires.ftc.teamcode.CustomBot.StateMachines;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class CBFlowerBarSM {
    public enum MotorState{
        DOWN,
        UP,
        IDLE
    }
    private Servo flowerBar;
    double flowerBarUp = 0.1077;
    double flowerBarDown = 0.3933;
    private CBFlowerBarSM.MotorState currentState = CBFlowerBarSM.MotorState.IDLE;
    public void init(HardwareMap hardwareMap){
        flowerBar = hardwareMap.get(Servo.class,"flower_bar");


    }

    public CBFlowerBarSM.MotorState getState(){return currentState;}

    public void setState(CBFlowerBarSM.MotorState newState){currentState=newState;}

    public void stop(){

        currentState= CBFlowerBarSM.MotorState.IDLE;
    }

    public void update(){
        switch (currentState){
            case UP:
                flowerBar.setPosition(flowerBarUp);
                break;
            case DOWN:
                flowerBar.setPosition(flowerBarDown);
                break;
            case IDLE:
                break;
        }
    }
}
