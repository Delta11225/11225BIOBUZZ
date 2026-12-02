package org.firstinspires.ftc.teamcode.TeleOp.StateMachines;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class LauncherCB {
    public enum LauncherState{
        IDLE,
        REVVING_UP,
        READY_TO_LAUNCH,
        LAUNCHING
    }
    public DcMotorEx leftFlyWheel;
    public DcMotorEx rightFlyWheel;

    //ask Norris PIDF values//
    public double F = 13.7; //forward feed
    public double P = 100; //proportion
    boolean lastDpadRightPressed = false;
    boolean isLastDpadLeftPressed = false;

    public final double TICKS_PER_MOTOR_REV = 28; //specific ticks per rev for the motor
    double RPMTolerance = 200;
    public double flywheelTargetRPM = 0;
    private LauncherState launcherState = LauncherState.IDLE;



    public void init(HardwareMap hardwareMap){
        leftFlyWheel = hardwareMap.get(DcMotorEx.class, "left_launcher");
        rightFlyWheel = hardwareMap.get(DcMotorEx.class, "right_laucher");

        leftFlyWheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        rightFlyWheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        leftFlyWheel.setDirection(DcMotorSimple.Direction.REVERSE);

        PIDFCoefficients PIDF = new PIDFCoefficients(
                P, //proportian
                0, // intergal
                0, // derivative
                F //fowardfeed
        );

        leftFlyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, PIDF);
        rightFlyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, PIDF);
    }
}
