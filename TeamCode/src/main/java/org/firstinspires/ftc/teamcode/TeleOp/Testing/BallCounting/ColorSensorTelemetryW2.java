package org.firstinspires.ftc.teamcode.TeleOp.Testing.BallCounting;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Color Sensor V3 Telemetry", group = "Testing")
public class ColorSensorTelemetryW2 extends LinearOpMode {

    private ColorSensor colorSensor;
    private DistanceSensor distanceSensor;

    @Override
    public void runOpMode() {
        colorSensor = hardwareMap.get(ColorSensor.class, "colorSensor");
        distanceSensor = hardwareMap.get(DistanceSensor.class, "colorSensor");

        String ballColor = "null";



        waitForStart();

        while (opModeIsActive()) {

            int red = colorSensor.red();
            int green = colorSensor.green();
            int blue = colorSensor.blue();
            int alpha = colorSensor.alpha();

            double distance = distanceSensor.getDistance(DistanceUnit.CM);

            telemetry.addData("Red",  red);
            telemetry.addData("Green",  green);
            telemetry.addData("Blue",  blue);
            telemetry.addData("Alpha",  alpha);
            telemetry.addData("Distance (cm)", "%.2f", distance);

            boolean colorsDetected = (red > 300 || green > 400 || blue > 300);

            if (distance < 5 && colorsDetected) {
                if (red > green && red > blue) {
                    ballColor = "red";
                } else if (blue > red && blue > green) {
                    ballColor = "blue";
                } else if (green > red && green > blue){
                    ballColor = "yellow";
                }
            }
            telemetry.addData("Ball Color",ballColor);
            telemetry.update();
        }
    }
}