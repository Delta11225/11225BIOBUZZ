package org.firstinspires.ftc.teamcode.CustomBot.StateMachines;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class CBPollenLauncherSM {
    //- - - 1. define all possible states - - -
    public enum LauncherState {
        IDLE,
        REVVING_UP,
        READY_TO_LAUNCH,
        LAUNCHING
    }

    // - - - 2. Hardware/Values - - -
    private DcMotorEx pollenLauncher;
    private Servo pollenGate = null;
    private final ElapsedTime launchTimer = new ElapsedTime();

    public static final double F = 15.45;
    public static final double P = 150;
    public static final double D = 0.03;

    // - - - 3. Constants - - -

    public static final double TICKS_PER_MOTOR_REV = 28;
    public static final double LAUNCH_TIME_MS = 2500;
    public static final double RPM_TOLERANCE = 60;
    public static final double POLLEN_TARGET_RPM = 2300;
    public static final double GATE_CLOSED = 0;
    public static final double GATE_OPEN = 0.07;

    // - - - 4. State Variables - - -
    private LauncherState pollenLauncherState = LauncherState.IDLE;

    // - - - 5. Initialization - - -

        public void init (HardwareMap hardwareMap) {
            pollenLauncher = hardwareMap.get(DcMotorEx.class, "pollen_launcher");
            pollenGate = hardwareMap.get(Servo.class, "pollen_gate");

            pollenLauncher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

            PIDFCoefficients PIDF = new PIDFCoefficients(
                    P,
                    0,
                    D,
                    F
            );
            pollenLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, PIDF);
            pollenLauncher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            pollenGate.setPosition(GATE_CLOSED);
        }

    // - - - 6. Getter and button methods for state - - -
        public LauncherState getLaunchState()   {

        return pollenLauncherState;
        }
        public double getRPM() {

        return pollenLauncher.getVelocity() * 60 / TICKS_PER_MOTOR_REV;
        }
        public void revPressed () {
            if (pollenLauncherState == LauncherState.IDLE) {
                pollenLauncherState = LauncherState.REVVING_UP;
            }
            else if (pollenLauncherState == LauncherState.REVVING_UP || pollenLauncherState == LauncherState.READY_TO_LAUNCH) {
                pollenLauncherState = LauncherState.IDLE;
            }
        }

        public void launchPressed () {
            if(pollenLauncherState == LauncherState.READY_TO_LAUNCH) {
                launchTimer.reset();
                pollenLauncherState = LauncherState.LAUNCHING;
            }
        }
    public boolean isRunning() {
        return pollenLauncherState != LauncherState.IDLE;
    }

    public void revUp() {
        if (pollenLauncherState == LauncherState.IDLE) {
            pollenLauncherState = LauncherState.REVVING_UP;
        }
    }

    public void spinDown() {
        if (pollenLauncherState != LauncherState.LAUNCHING) {
            pollenLauncherState = LauncherState.IDLE;
        }
    }


    // - - - 7. stop() method for TeleOp end - - -
    public void stop() {
        pollenLauncher.setVelocity(0);
        pollenGate.setPosition(GATE_CLOSED);
        pollenLauncherState = LauncherState.IDLE;
    }


    public void update(double flywheelTargetRPM) {

        double flywheelTargetTPS = (flywheelTargetRPM/60.0)*TICKS_PER_MOTOR_REV;
        double flywheelRPM = getRPM();

        switch (pollenLauncherState) {
            case IDLE:
                pollenLauncher.setPower(0);
                pollenGate.setPosition(GATE_CLOSED);
                //Goes to REVVING_UP when rev button is pressed (button)
                //Outputs: flywheel is off and pollenGate is closed
                break;
            case REVVING_UP:
                pollenLauncher.setVelocity(flywheelTargetTPS);
                if(Math.abs(flywheelRPM-flywheelTargetRPM)< RPM_TOLERANCE){
                    pollenLauncherState = LauncherState.READY_TO_LAUNCH;
                }
                pollenGate.setPosition(GATE_CLOSED);
                //Goes to READY_TO_LAUNCH when target RPM is reached (automatic)
                //Goes to IDLE when rev button is pressed (button)
                //Outputs: flywheel is going to target speed and pollenGate is closed
                break;
            case READY_TO_LAUNCH:
                pollenLauncher.setVelocity(flywheelTargetTPS);
                pollenGate.setPosition(GATE_CLOSED);
                //Goes to LAUNCHING when launch button is pressed (button)
                //Goes to IDLE when rev button is pressed (button)
                //Outputs: flywheel is holding target speed and pollenGate is closed
                break;
            case LAUNCHING:
                pollenLauncher.setVelocity(flywheelTargetTPS);
                pollenGate.setPosition(GATE_OPEN);
                if (launchTimer.milliseconds() >= LAUNCH_TIME_MS) {
                    pollenLauncherState = LauncherState.IDLE;
                }
                //Goes to IDLE once launch timer is up (automatic)
                //Rev press is ignored during LAUNCHING state
                //Outputs: flywheel is holding target speed and pollenGate is open
                break;
        }
    }
}
