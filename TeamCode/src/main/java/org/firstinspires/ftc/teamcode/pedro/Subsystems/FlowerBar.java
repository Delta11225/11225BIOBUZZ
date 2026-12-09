package org.firstinspires.ftc.teamcode.pedro.Subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class FlowerBar {
    private final Servo flowerBar;
    double FLOWER_BAR_UP = 0.83;
    double FLOWER_BAR_DOWN = 0.05;

    public FlowerBar(HardwareMap hardwareMap){
        flowerBar = hardwareMap.get(Servo.class, "flower_arm");
    }

    public Command flowerBarDown(){
        return new CommandBuilder()
                .requiring(flowerBar)

                .setExecute(() -> {
                    flowerBar.setPosition(FLOWER_BAR_DOWN);
                })
                .setDone(()->{
                    return flowerBar.getPosition() == FLOWER_BAR_DOWN;
                        });
    }
    public Command flowerBarUp(){
        return new CommandBuilder()
                .requiring(flowerBar)

                .setExecute(() -> {
                    flowerBar.setPosition(FLOWER_BAR_UP);
                })
                .setDone(()->{
                    return flowerBar.getPosition() == FLOWER_BAR_UP;
                        });
    }
    public void initFlower(){
        flowerBar.setPosition(FLOWER_BAR_UP);
    }
}
