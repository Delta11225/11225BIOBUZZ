package org.firstinspires.ftc.teamcode.CustomBot.StateMachines;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class CBNectarLauncherSM {
    //- - - 1. define all possible states - - -
    public enum LauncherState {
        IDLE,
        HIVE_REVVING_UP,
        HIVE_READY_TO_LAUNCH,
        HIVE_LAUNCHING,
        FLOWER_REVVING_UP,
        FLOWER_READY_TO_LAUNCH,
        FLOWER_LAUNCHING
    }

    // - - - 2. Hardware/Values - - -
    private DcMotorEx launcher;
    private Servo gate = null;
    private final ElapsedTime launchTimer = new ElapsedTime();

    public static final double HIVE_F = 13.6741;
    public static final double HIVE_P = 150;
    public static final double HIVE_D = 0.03;
    public static final double FLOWER_F = 0;
    public static final double FLOWER_P = 0;
    public static final double FLOWER_D = 0;

    // - - - 3. Constants - - -

    public static final double TICKS_PER_MOTOR_REV = 28;
    public static final double LAUNCH_TIME_MS = 2500;
    public static final double HIVE_RPM_TOLERANCE = 60;
    public static final double HIVE_NECTAR_TARGET_RPM = 2400;
    public static final double FLOWER_LAUNCH_TARGET_RPM = 1000;
    public static final double FLOWER_RPM_TOLERANCE = 50;
    public static final double GATE_CLOSED = 0;
    public static final double GATE_OPEN = 0.09;

    // - - - 4. State Variables - - -
    private LauncherState launcherState = LauncherState.IDLE;

    // - - - 5. Initialization - - -

    public void init(HardwareMap hardwareMap) {
        launcher = hardwareMap.get(DcMotorEx.class, "NectarLauncher");
        gate = hardwareMap.get(Servo.class, "NectarGate");
        PIDFCoefficients HIVE_PIDF = new PIDFCoefficients(
                HIVE_P,
                0,
                HIVE_D,
                HIVE_F
        );
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, HIVE_PIDF);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);


        PIDFCoefficients FLOWER_PIDF = new PIDFCoefficients(
                FLOWER_P,
                0,
                FLOWER_D,
                FLOWER_F
        );

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // - - - 6. Getter and button methods for state - - -
    public LauncherState getLaunchState() {
        return launcherState;
    }

    public double getRPM() {

        return launcher.getVelocity() * 60 / TICKS_PER_MOTOR_REV;
    }

    public void HiveRevPressed() {
        if (launcherState == LauncherState.IDLE) {
            launcherState = LauncherState.HIVE_REVVING_UP;
        } else if (launcherState == LauncherState.HIVE_REVVING_UP || launcherState == LauncherState.HIVE_READY_TO_LAUNCH) {
            launcherState = LauncherState.IDLE;
        }
    }

    public void HiveLaunchPressed() {
        if (launcherState == LauncherState.HIVE_READY_TO_LAUNCH) {
            launchTimer.reset();
            launcherState = LauncherState.HIVE_LAUNCHING;
        }
    }

    public void FlowerRevPressed() {
        if(launcherState == LauncherState.IDLE)  {
            launcherState = LauncherState.FLOWER_REVVING_UP;
        } else if (launcherState == LauncherState.FLOWER_REVVING_UP || launcherState == LauncherState.FLOWER_READY_TO_LAUNCH) {
            launcherState = LauncherState.IDLE;
        }
    }

    public void FlowerLaunchPressed() {
        if (launcherState == LauncherState.FLOWER_READY_TO_LAUNCH) {
            launchTimer.reset();
            launcherState = LauncherState.FLOWER_LAUNCHING;
        }
    }


    // - - - 7. stop() method for TeleOp end - - -
    public void stop() {
        launcher.setVelocity(0);
        gate.setPosition(GATE_CLOSED);
        launcherState = LauncherState.IDLE;
    }


    public void update() {

        PIDFCoefficients HIVE_PIDF = new PIDFCoefficients(
                HIVE_P,
                0,
                HIVE_D,
                HIVE_F
        );

        PIDFCoefficients FLOWER_PIDF = new PIDFCoefficients(
                FLOWER_P,
                0,
                FLOWER_D,
                FLOWER_F
        );

        double flywheelTargetRPM = 0;
        if (launcherState == LauncherState.HIVE_REVVING_UP
                || launcherState == LauncherState.HIVE_READY_TO_LAUNCH
                || launcherState == LauncherState.HIVE_LAUNCHING) {
            flywheelTargetRPM = HIVE_NECTAR_TARGET_RPM;
        } else if (launcherState == LauncherState.FLOWER_REVVING_UP
                || launcherState == LauncherState.FLOWER_READY_TO_LAUNCH
                || launcherState == LauncherState.FLOWER_LAUNCHING) {
            flywheelTargetRPM = FLOWER_LAUNCH_TARGET_RPM;
        }
        double flywheelTargetTPS = (flywheelTargetRPM / 60.0) * TICKS_PER_MOTOR_REV;
        double flywheelRPM = getRPM();

        switch (launcherState) {
            case IDLE:
                launcher.setPower(0);
                gate.setPosition(GATE_CLOSED);
                //Goes to HIVE_REVVING_UP when rev button is pressed (button)
                //Outputs: flywheel is off and gate is closed
                break;
            case HIVE_REVVING_UP:
                launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, HIVE_PIDF);
                launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                launcher.setVelocity(flywheelTargetTPS);
                if (Math.abs(flywheelRPM - flywheelTargetRPM) < HIVE_RPM_TOLERANCE) {
                    launcherState = LauncherState.HIVE_READY_TO_LAUNCH;
                }
                gate.setPosition(GATE_CLOSED);
                //Goes to HIVE_READY_TO_LAUNCH when target RPM is reached (automatic)
                //Goes to IDLE when rev button is pressed (button)
                //Outputs: flywheel is going to target speed and gate is closed
                break;
            case HIVE_READY_TO_LAUNCH:
                launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, HIVE_PIDF);
                launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                gate.setPosition(GATE_CLOSED);
                //Goes to HIVE_LAUNCHING when launch button is pressed (button)
                //Goes to IDLE when rev button is pressed (button)
                //Outputs: flywheel is holding target speed and gate is closed
                break;
            case HIVE_LAUNCHING:
                launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, HIVE_PIDF);
                launcher.setVelocity(flywheelTargetTPS);
                gate.setPosition(GATE_OPEN);
                if (launchTimer.milliseconds() >= LAUNCH_TIME_MS) {
                    launcherState = LauncherState.IDLE;
                }
                //Goes to IDLE once launch timer is up (automatic)
                //Rev press is ignored during HIVE_LAUNCHING state
                //Outputs: flywheel is holding target speed and gate is open
                break;
            case FLOWER_REVVING_UP:
                launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, FLOWER_PIDF);
                launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                launcher.setVelocity(flywheelTargetTPS);
                if (Math.abs(flywheelRPM - flywheelTargetRPM) < FLOWER_RPM_TOLERANCE) {
                    launcherState = LauncherState.FLOWER_READY_TO_LAUNCH;
                }
                gate.setPosition(GATE_CLOSED);
                break;
            case FLOWER_READY_TO_LAUNCH:
                launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, FLOWER_PIDF);
                launcher.setVelocity(flywheelTargetTPS);
                gate.setPosition(GATE_CLOSED);
                break;
            case FLOWER_LAUNCHING:
                launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, FLOWER_PIDF);
                launcher.setVelocity(flywheelTargetTPS);
                gate.setPosition(GATE_OPEN);
                if (launchTimer.milliseconds() >= LAUNCH_TIME_MS) {
                    launcherState = LauncherState.IDLE;
                }
                break;
        }
    }
}