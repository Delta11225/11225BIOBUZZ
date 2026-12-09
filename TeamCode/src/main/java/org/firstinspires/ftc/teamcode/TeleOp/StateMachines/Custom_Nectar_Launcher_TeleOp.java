package org.firstinspires.ftc.teamcode.TeleOp.StateMachines;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.CustomBot.StateMachines.CBNectarLauncherSM;

@TeleOp
public class Custom_Nectar_Launcher_TeleOp extends OpMode {
    private final CBNectarLauncherSM launcher = new CBNectarLauncherSM();

    @Override
    public void init() {
        launcher.init(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad2.xWasPressed()) {
            launcher.HiveRevPressed();
        }
        if (gamepad2.rightTriggerWasPressed()) {
            launcher.HiveLaunchPressed();
        }
        if (gamepad2.aWasPressed()) {
            launcher.FlowerRevPressed();
        }
        if (gamepad2.leftTriggerWasPressed())
            launcher.FlowerLaunchPressed();

        launcher.update();

        telemetry.addData("State", launcher.getLaunchState());
        telemetry.addData("RPM", launcher.getRPM());


    }

    @Override
    public void stop() {
        launcher.stop();
    }
}
