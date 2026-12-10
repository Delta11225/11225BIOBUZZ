package org.firstinspires.ftc.teamcode.TeleOp.Testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.CustomBot.StateMachines.CBPollenLauncherSM;

@TeleOp
public class Custom_Pollen_Launcher_TeleOp extends OpMode {
    private final CBPollenLauncherSM launcher = new CBPollenLauncherSM();

    @Override
    public void init() {
        launcher.init(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.xWasPressed()) {
            launcher.revPressed();
        }
        if (gamepad1.yWasPressed()) {
            launcher.launchPressed();
        }

        launcher.update();

        telemetry.addData("State", launcher.getLaunchState());
        telemetry.addData("RPM", launcher.getRPM());


    }

    @Override
    public void stop() {
        launcher.stop();
    }
}
