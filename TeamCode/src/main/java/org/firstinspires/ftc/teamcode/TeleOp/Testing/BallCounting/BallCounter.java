package org.firstinspires.ftc.teamcode.TeleOp.Testing.BallCounting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Ball Counter", group = "Testing")
public class BallCounter extends OpMode {
    private DistanceSensor distanceSensor;
    int ballCount = 0;
    boolean ballDetectionNow;
    boolean ballDetectionLastLoop = false;
    @Override
    public void init(){
        distanceSensor = hardwareMap.get(DistanceSensor.class, "distance_sensor");
        telemetry.addData("Status", "Initialized");
    }
    @Override
    public void loop(){
        double distanceCm = distanceSensor.getDistance(DistanceUnit.CM);

        //turning the double from the distance sensor into a boolean
        if (distanceCm < 4.0) {
            ballDetectionNow = true;
        }
        else if (distanceCm >= 4.0) {
            ballDetectionNow = false;
        }

        //Increasing the ball count only time the ball count is true
        //Only counts once when ball count is true
        if (ballDetectionNow == true && ballDetectionLastLoop == false){
            ballCount += 1;
        }
        ballDetectionLastLoop = ballDetectionNow;

        if (distanceCm < 4.0){
            telemetry.addData("Alert","Object detected within 4 cm!");




            telemetry.addData("Ball Count", ballCount);
            //nested addData rounds distance to the 2nd decimal point and then gives it to the outer method to display the units of measurement (cm)
            telemetry.addData("Distance (cm)", String.format("%.2f", distanceCm));
            telemetry.addData("Ball detected", ballDetectionNow);


        }
    }
}
