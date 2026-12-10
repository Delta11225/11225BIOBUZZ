package org.firstinspires.ftc.teamcode.TeleOp.Testing.BallCounting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Ball Counter 2", group = "Testing")
public class BallCounter2Sensor extends OpMode {
    private DistanceSensor distanceSensor1;
    private DistanceSensor distanceSensor2;
    int ballCount = 0;
    boolean ballDetectionNow;
    boolean ballDetectionLastLoop = false;
    @Override
    public void init(){
        //initializing both distance sensors separately because there is one on each side
        distanceSensor1 = hardwareMap.get(DistanceSensor.class, "distance_sensor1");
        distanceSensor2 = hardwareMap.get(DistanceSensor.class, "distance_sensor2");
        telemetry.addData("Status", "Initialized");
    }
    @Override
    public void loop(){
        double distanceCm1 = distanceSensor1.getDistance(DistanceUnit.CM);//long range
        double distanceCm2 = distanceSensor2.getDistance(DistanceUnit.CM);//short range

        //turning the double from the distance sensor into a boolean
        if ((distanceCm1 < 3.0) || (distanceCm2 < 1.5)){
            ballDetectionNow = true;
        }
        else if ((distanceCm1 >= 3.0) && (distanceCm2 >= 1.5)){
            ballDetectionNow = false;
        }

        //Increasing the ball count only time the ball count is true
        //Only counts once when ball count is true
        if (ballDetectionNow == true && ballDetectionLastLoop == false){
            ballCount += 1;
        }
        ballDetectionLastLoop = ballDetectionNow;



        telemetry.addData("Ball Count", ballCount);
            //nested addData rounds distance to the 2nd decimal point and then gives it to the outer method to display the units of measurement (cm)
            telemetry.addData("Sensor 1 Distance", distanceCm1);
            telemetry.addData("Sensor 2 Distance", distanceCm2);
            telemetry.addData("Distance (cm)", String.format("%.2f", distanceCm1));
            telemetry.addData("Distance (cm)", String.format("%.2f", distanceCm2));
            telemetry.addData("Ball detected", ballDetectionNow);


    }
}
