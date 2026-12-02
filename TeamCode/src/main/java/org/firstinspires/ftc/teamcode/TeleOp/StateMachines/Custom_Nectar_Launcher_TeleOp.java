package org.firstinspires.ftc.teamcode.TeleOp.StateMachines;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.CustomBot.Custom_Nectar_Launcher_SM_JN;

@TeleOp
public class Custom_Nectar_Launcher_TeleOp extends OpMode {
    private final Custom_Nectar_Launcher_SM_JN launcher = new Custom_Nectar_Launcher_SM_JN();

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

        launcher.update(Custom_Nectar_Launcher_SM_JN.NECTAR_TARGET_RPM);

        telemetry.addData("State", launcher.getLaunchState());
        telemetry.addData("RPM", launcher.getRPM());


    }

    @Override
    public void stop() {
        launcher.stop();
    }
}
