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
    private DcMotorEx nectarLauncher;
    private Servo nectarGate = null;
    private final ElapsedTime launchTimer = new ElapsedTime();

    public static final double HIVE_F = 13.6741;
    public static final double HIVE_P = 160;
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
    private LauncherState nectarLauncherState = LauncherState.IDLE;

    // - - - 5. Initialization - - -

    public void init(HardwareMap hardwareMap) {
        nectarLauncher = hardwareMap.get(DcMotorEx.class, "nectar_launcher");
        nectarGate = hardwareMap.get(Servo.class, "nectar_gate");
        PIDFCoefficients HIVE_PIDF = new PIDFCoefficients(
                HIVE_P,
                0,
                HIVE_D,
                HIVE_F
        );
        nectarLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, HIVE_PIDF);
        nectarLauncher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);


        PIDFCoefficients FLOWER_PIDF = new PIDFCoefficients(
                FLOWER_P,
                0,
                FLOWER_D,
                FLOWER_F
        );

        nectarLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarLauncher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        nectarGate.setPosition(GATE_CLOSED);
    }

    // - - - 6. Getter and button methods for state - - -
    public LauncherState getLaunchState() {
        return nectarLauncherState;
    }

    public double getRPM() {

        return nectarLauncher.getVelocity() * 60 / TICKS_PER_MOTOR_REV;
    }

    public void HiveRevPressed() {
        if (nectarLauncherState == LauncherState.IDLE) {
            nectarLauncherState = LauncherState.HIVE_REVVING_UP;
        } else if (nectarLauncherState == LauncherState.HIVE_REVVING_UP || nectarLauncherState == LauncherState.HIVE_READY_TO_LAUNCH) {
            nectarLauncherState = LauncherState.IDLE;
        }
    }

    public void HiveLaunchPressed() {
        if (nectarLauncherState == LauncherState.HIVE_READY_TO_LAUNCH) {
            launchTimer.reset();
            nectarLauncherState = LauncherState.HIVE_LAUNCHING;
        }
    }

    public void FlowerRevPressed() {
        if(nectarLauncherState == LauncherState.IDLE)  {
            nectarLauncherState = LauncherState.FLOWER_REVVING_UP;
        } else if (nectarLauncherState == LauncherState.FLOWER_REVVING_UP || nectarLauncherState == LauncherState.FLOWER_READY_TO_LAUNCH) {
            nectarLauncherState = LauncherState.IDLE;
        }
    }

    public void FlowerLaunchPressed() {
        if (nectarLauncherState == LauncherState.FLOWER_READY_TO_LAUNCH) {
            launchTimer.reset();
            nectarLauncherState = LauncherState.FLOWER_LAUNCHING;
        }
    }
    public boolean isRunning() {
        return nectarLauncherState != LauncherState.IDLE;
    }

    public void hiveRevUp() {
        if (nectarLauncherState == LauncherState.IDLE) {
            nectarLauncherState = LauncherState.HIVE_REVVING_UP;
        }
    }

    public void spinDown() {
        if (nectarLauncherState != LauncherState.HIVE_LAUNCHING
                && nectarLauncherState != LauncherState.FLOWER_LAUNCHING) {
            nectarLauncherState = LauncherState.IDLE;
        }
    }


    // - - - 7. stop() method for TeleOp end - - -
    public void stop() {
        nectarLauncher.setVelocity(0);
        nectarGate.setPosition(GATE_CLOSED);
        nectarLauncherState = LauncherState.IDLE;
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
        if (nectarLauncherState == LauncherState.HIVE_REVVING_UP
                || nectarLauncherState == LauncherState.HIVE_READY_TO_LAUNCH
                || nectarLauncherState == LauncherState.HIVE_LAUNCHING) {
            flywheelTargetRPM = HIVE_NECTAR_TARGET_RPM;
        } else if (nectarLauncherState == LauncherState.FLOWER_REVVING_UP
                || nectarLauncherState == LauncherState.FLOWER_READY_TO_LAUNCH
                || nectarLauncherState == LauncherState.FLOWER_LAUNCHING) {
            flywheelTargetRPM = FLOWER_LAUNCH_TARGET_RPM;
        }
        double flywheelTargetTPS = (flywheelTargetRPM / 60.0) * TICKS_PER_MOTOR_REV;
        double flywheelRPM = getRPM();

        switch (nectarLauncherState) {
            case IDLE:
                nectarLauncher.setPower(0);
                nectarGate.setPosition(GATE_CLOSED);
                //Goes to HIVE_REVVING_UP when rev button is pressed (button)
                //Outputs: flywheel is off and nectarGate is closed
                break;
            case HIVE_REVVING_UP:
                nectarLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, HIVE_PIDF);
                nectarLauncher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                nectarLauncher.setVelocity(flywheelTargetTPS);
                if (Math.abs(flywheelRPM - flywheelTargetRPM) < HIVE_RPM_TOLERANCE) {
                    nectarLauncherState = LauncherState.HIVE_READY_TO_LAUNCH;
                }
                nectarGate.setPosition(GATE_CLOSED);
                //Goes to HIVE_READY_TO_LAUNCH when target RPM is reached (automatic)
                //Goes to IDLE when rev button is pressed (button)
                //Outputs: flywheel is going to target speed and nectarGate is closed
                break;
            case HIVE_READY_TO_LAUNCH:
                nectarLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, HIVE_PIDF);
                nectarLauncher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                nectarGate.setPosition(GATE_CLOSED);
                //Goes to HIVE_LAUNCHING when launch button is pressed (button)
                //Goes to IDLE when rev button is pressed (button)
                //Outputs: flywheel is holding target speed and nectarGate is closed
                break;
            case HIVE_LAUNCHING:
                nectarLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, HIVE_PIDF);
                nectarLauncher.setVelocity(flywheelTargetTPS);
                nectarGate.setPosition(GATE_OPEN);
                if (launchTimer.milliseconds() >= LAUNCH_TIME_MS) {
                    nectarLauncherState = LauncherState.IDLE;
                }
                //Goes to IDLE once launch timer is up (automatic)
                //Rev press is ignored during HIVE_LAUNCHING state
                //Outputs: flywheel is holding target speed and nectarGate is open
                break;
            case FLOWER_REVVING_UP:
                nectarLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, FLOWER_PIDF);
                nectarLauncher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                nectarLauncher.setVelocity(flywheelTargetTPS);
                if (Math.abs(flywheelRPM - flywheelTargetRPM) < FLOWER_RPM_TOLERANCE) {
                    nectarLauncherState = LauncherState.FLOWER_READY_TO_LAUNCH;
                }
                nectarGate.setPosition(GATE_CLOSED);
                break;
            case FLOWER_READY_TO_LAUNCH:
                nectarLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, FLOWER_PIDF);
                nectarLauncher.setVelocity(flywheelTargetTPS);
                nectarGate.setPosition(GATE_CLOSED);
                break;
            case FLOWER_LAUNCHING:
                nectarLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, FLOWER_PIDF);
                nectarLauncher.setVelocity(flywheelTargetTPS);
                nectarGate.setPosition(GATE_OPEN);
                if (launchTimer.milliseconds() >= LAUNCH_TIME_MS) {
                    nectarLauncherState = LauncherState.IDLE;
                }
                break;
        }
    }
}