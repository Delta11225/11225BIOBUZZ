package org.firstinspires.ftc.teamcode.TeleOp.Testing.BallCounting;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Color Sensor Normalized V3 Telemetry", group = "Testing")
public class ColorSensorTelemetryW extends LinearOpMode {

    private NormalizedColorSensor colorSensor;

    @Override
    public void runOpMode() {
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");

        waitForStart();

        while (opModeIsActive()) {
            NormalizedRGBA colors = colorSensor.getNormalizedColors();
            int androidColor = colors.toColor();

            telemetry.addData("Red", "%.3f", colors.red);
            telemetry.addData("Green", "%.3f", colors.green);
            telemetry.addData("Blue", "%.3f", colors.blue);
            telemetry.addData("Alpha", "%.3f", colors.alpha);

            telemetry.addData("Hue", "%.1f", JavaUtil.colorToHue(androidColor));
            telemetry.addData("Saturation", "%.3f", JavaUtil.colorToSaturation(androidColor));
            telemetry.addData("Value", "%.3f", JavaUtil.colorToValue(androidColor));

            if (colorSensor instanceof DistanceSensor) {
                double cm = ((DistanceSensor) colorSensor).getDistance(DistanceUnit.CM);
                telemetry.addData("Distance (cm)", "%.2f", cm);
            }

            telemetry.update();
        }
    }
}