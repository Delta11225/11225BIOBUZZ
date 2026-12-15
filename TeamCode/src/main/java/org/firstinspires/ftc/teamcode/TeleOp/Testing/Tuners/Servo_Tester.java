package org.firstinspires.ftc.teamcode.TeleOp.Testing.Tuners;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
@TeleOp
public class Servo_Tester extends OpMode {
    public Servo nectar_gate = null;
    double[] stepSizes = {0.1, 0.01, 0.001, 0.0001};
    int stepIndex = 1;
    double servoChange = 0;
    @Override
    public void init() {
        nectar_gate = hardwareMap.get(Servo.class, "NectarGate");
    }

    @Override
    public void loop() {

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        else if (gamepad1.dpadUpWasPressed()){
            servoChange += stepSizes[stepIndex];
        }
        else if (gamepad1.dpadDownWasPressed()){
            servoChange -= stepSizes[stepIndex];
        }
        nectar_gate.setPosition(servoChange);
        telemetry.addData("Position", nectar_gate.getPosition());
        telemetry.addData("servoChange", servoChange);
        telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);

    }
}
