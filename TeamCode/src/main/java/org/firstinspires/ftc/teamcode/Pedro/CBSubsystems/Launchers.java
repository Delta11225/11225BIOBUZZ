package org.firstinspires.ftc.teamcode.Pedro.CBSubsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Launchers {
    private final DcMotorEx pLauncher;
    private final DcMotorEx nLauncher;
    private final Servo pollenGate;
    private final Servo nectarGate;
    public ElapsedTime plaunchTime = new ElapsedTime();
    public ElapsedTime nlaunchTime = new ElapsedTime();
    public final double TICKS_PER_MOTOR_REV = 28;
    public double RPMTolerance = 150;
    public double pF = 15.45;
    public double pP = 100;
    public double pD = 0.03;
    public double nF = 13.6741;
    public double nP = 150;
    public double nD = 0.03;

    public Launchers(HardwareMap hardwareMap){
        PIDFCoefficients pPIDF = new PIDFCoefficients(
                pP, //P - Corrects based on how far the actual velocity is from the target velocity
                0, //I - not necessary for launch motors
                pD, //D - not necessary for launch motors
                pF //F - Baseline velocity coefficient (usually 1) Ex: (1 x 3300)
        );
        PIDFCoefficients nPIDF = new PIDFCoefficients(
                nP, //P - Corrects based on how far the actual velocity is from the target velocity
                0, //I - not necessary for launch motors
                nD, //D - not necessary for launch motors
                nF //F - Baseline velocity coefficient (usually 1) Ex: (1 x 3300)
        );

        pLauncher = hardwareMap.get(DcMotorEx.class, "pollen_launcher");
        pLauncher.setDirection(DcMotor.Direction.FORWARD);
        pLauncher.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        pLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pPIDF);
        pLauncher.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        nLauncher = hardwareMap.get(DcMotorEx.class, "nectar_launcher");
        nLauncher.setDirection(DcMotor.Direction.FORWARD);
        nLauncher.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        nLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, nPIDF);
        nLauncher.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        pollenGate = hardwareMap.get(Servo.class, "pollen_gate");
        nectarGate = hardwareMap.get(Servo.class, "nectar_gate");
    }

    public Command pollenLaunchSeconds(double launchDuration, double launchRPM){
        return new CommandBuilder()
                .requiring(pLauncher, pollenGate)
                .setStart(() -> {
                    plaunchTime.reset();
                })
                .setExecute(() -> {
                    double currentFlywheelRPM = (pLauncher.getVelocity()*60/TICKS_PER_MOTOR_REV);
                    pLauncher.setVelocity((launchRPM/60)*TICKS_PER_MOTOR_REV);

                    if(Math.abs(currentFlywheelRPM-launchRPM)<RPMTolerance){
                        pollenGate.setPosition(0.07);
                    }
                })
                .setDone(() -> {
                    return plaunchTime.seconds() >= launchDuration;
                })
                .setEnd((endCondition) -> {
                    pollenGate.setPosition(0);
                    pLauncher.setVelocity(0);
                });
    }
    public Command nectarLaunchSeconds(double launchDuration, double launchRPM){
        return new CommandBuilder()
                .requiring(nLauncher, nectarGate)
                .setStart(() -> {
                    nlaunchTime.reset();
                })
                .setExecute(() -> {
                    double currentFlywheelRPM = (nLauncher.getVelocity()*60/TICKS_PER_MOTOR_REV);
                    nLauncher.setVelocity((launchRPM/60)*TICKS_PER_MOTOR_REV);

                    if(Math.abs(currentFlywheelRPM-launchRPM)<RPMTolerance){
                        nectarGate.setPosition(0.09);
                    }
                })
                .setDone(() -> {
                    return nlaunchTime.seconds() >= launchDuration;
                })
                .setEnd((endCondition) -> {
                    nectarGate.setPosition(0);
                    nLauncher.setVelocity(0);
                });
    }
    public void initGates(){
        pollenGate.setPosition(0);
        nectarGate.setPosition(0);
    }
}
