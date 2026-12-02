package org.firstinspires.ftc.teamcode.TeleOp.Testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Ball Counter", group = "Testing")
public class BallCounter extends OpMode {
    private DistanceSensor distanceSensor;
    int ballCount = 0;
    boolean ballDetectionNow;
    @Override
    public void init(){
        distanceSensor = hardwareMap.get(DistanceSensor.class, "distance_sensor");
        telemetry.addData("Status", "Initialized");
    }
    @Override
    public void loop(){
        double distanceCm = distanceSensor.getDistance(DistanceUnit.CM);

        if (distanceCm < 6.0) {
            ballDetectionNow = true;
        }
        if (distanceCm >= 6.0) {
            ballDetectionNow = false;
        }

        telemetry.addData("Ball Count", ballCount);
        //nested addData rounds distance to the 2nd decimal point and then gives it to the outer method to display the units of measurement (cm)
        telemetry.addData("Distance (cm)", String.format("%.2f", distanceCm));

        if (distanceCm < 6.0){
            telemetry.addData("Alert","Object detected within 6 cm!");
            ballCount += 1;

        }
    }
}
