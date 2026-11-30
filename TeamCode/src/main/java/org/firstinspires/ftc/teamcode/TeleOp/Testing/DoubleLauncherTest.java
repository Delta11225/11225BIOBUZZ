package org.firstinspires.ftc.teamcode.TeleOp.Testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class DoubleLauncherTest extends OpMode {
    public Servo nectarGate;
    public Servo pollenGate;
    public DcMotorEx nectarLauncher;
    public DcMotorEx pollenLauncher;
    public double pF = 25.106;
    public double pP = 173.0211;
    public double pD = 0.03;
    public double nF = 12.751;
    public double nP = 170;
    public double nD = 0.03;
    public double pRPM = 2190;
    public double nRPM = 2275;
    public double pGateOpen = 0.1;
    public double pGateClosed = 0.5;
    public double nGateOpen = 0;
    public double nGateClosed = 0.455;

    public final double TICKS_PER_MOTOR_REV = 28;
    double nTargetTPS = (nRPM/60.0)*TICKS_PER_MOTOR_REV;
    double pTargetTPS = (pRPM/60.0)*TICKS_PER_MOTOR_REV;


    @Override
    public void init() {
        nectarGate = hardwareMap.get(Servo.class, "nectar_gate");
        pollenGate = hardwareMap.get(Servo.class, "pollen_gate");
        nectarLauncher = hardwareMap.get(DcMotorEx.class, "nectar_launcher");
        pollenLauncher = hardwareMap.get(DcMotorEx.class, "pollen_launcher");

        pollenLauncher.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        nectarLauncher.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients nPIDF = new PIDFCoefficients(
                nP, //P - Corrects based on how far the actual velocity is from the target velocity
                0, //I - not nessecary for launch motors
                nD,
                nF //F - Baseline velocity coefficient (usually 1) Ex: (1 x 3300)
        );

        PIDFCoefficients pPIDF = new PIDFCoefficients(
                pP, //P - Corrects based on how far the actual velocity is from the target velocity
                0, //I - not nessecary for launch motors
                pD,
                pF //F - Baseline velocity coefficient (usually 1) Ex: (1 x 3300)
        );

        pollenLauncher.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, pPIDF);
        pollenLauncher.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        nectarLauncher.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, nPIDF);
        nectarLauncher.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        pollenGate.setPosition(pGateClosed);
        nectarGate.setPosition(nGateClosed);
    }

    @Override
    public void loop() {
        if (gamepad1.a) {
            nectarLauncher.setVelocity(nTargetTPS);
            pollenLauncher.setVelocity(pTargetTPS);

            pollenGate.setPosition(pGateOpen);
            nectarGate.setPosition(nGateOpen);
        }
        else{
            nectarLauncher.setVelocity(nTargetTPS);
            pollenLauncher.setVelocity(pTargetTPS);

            pollenGate.setPosition(pGateClosed);
            nectarGate.setPosition(nGateClosed);
        }

    }

    @Override
    public void stop(){
        pollenLauncher.setVelocity(0);
        nectarLauncher.setVelocity(0);
    }
}
