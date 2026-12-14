package org.firstinspires.ftc.teamcode.TeleOp.Testing.Tuners;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/*
 * Controls (gamepad1):
 *   Right bumper  : target RPM +10
 *   Left bumper   : target RPM -10
 *   Y             : spin flywheel up to target RPM
 *   A             : stop flywheel
 *   D-pad Up/Down : P + / - (by current step size)
 *   D-pad Right/Left : F + / - (by current step size)
 *   B             : cycle step size
 */
@TeleOp
public class Flywheel_PIDF_RPM_Tuner_JN extends OpMode {
    public DcMotorEx flywheelMotor;

    static final double TICKS_PER_MOTOR_REV = 28;
    static final double RPM_STEP = 10;

    // RPM settings
    double targetRPM = 1400;      // adjusted with bumpers
    boolean flywheelRunning = false;

    // PIDF settings
    double P = 0;
    double F = 0;
    double D = 0;
    double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001, 0.0001};
    int stepIndex = 1;

    @Override
    public void init() {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        applyPIDF();
        coast();   // start stopped, spinning freely
        telemetry.addLine("Init complete");
    }

    @Override
    public void loop() {
        boolean pidfChanged = false;

        // ---------- RPM controls (bumpers, Y, A) ----------
        if (gamepad1.rightBumperWasPressed()) {
            targetRPM += RPM_STEP;
        }
        if (gamepad1.leftBumperWasPressed()) {
            targetRPM = Math.max(0, targetRPM - RPM_STEP);
        }
        if (gamepad1.yWasPressed() && !flywheelRunning) {
            flywheelRunning = true;
            flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            applyPIDF();
        }
        if (gamepad1.aWasPressed() && flywheelRunning) {
            flywheelRunning = false;
            coast();
        }

        // ---------- PIDF controls (D-pad, B) ----------
        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }
        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
            pidfChanged = true;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            F = Math.max(0, F - stepSizes[stepIndex]);
            pidfChanged = true;
        }
        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
            pidfChanged = true;
        }
        if (gamepad1.dpadDownWasPressed()) {
            P = Math.max(0, P - stepSizes[stepIndex]);
            pidfChanged = true;
        }
        if (gamepad1.rightTriggerWasPressed()) {
            D += stepSizes[stepIndex];
            pidfChanged = true;
        }
        if (gamepad1.leftTriggerWasPressed()) {
            D = Math.max(0, D - stepSizes[stepIndex]);
            pidfChanged = true;
        }

        // Only send new coefficients to the hub when they actually change
        if (pidfChanged) {
            applyPIDF();
        }

        // ---------- Command the motor ----------
        // When stopped we send nothing, so the flywheel coasts
        double commandedRPM = flywheelRunning ? targetRPM : 0;
        if (flywheelRunning) {
            double targetTPS = (commandedRPM / 60.0) * TICKS_PER_MOTOR_REV;
            flywheelMotor.setVelocity(targetTPS);
        }

        // ---------- Read back ----------
        double actualTPS = flywheelMotor.getVelocity();
        double actualRPM = actualTPS * 60.0 / TICKS_PER_MOTOR_REV;
        double error = commandedRPM - actualRPM;

        // ---------- Telemetry ----------
        telemetry.addData("Flywheel", flywheelRunning ? "RUNNING (A to stop)" : "STOPPED (Y to run)");
        telemetry.addData("Target RPM", "%.0f (Bumpers L-/R+)", targetRPM);
        telemetry.addData("Commanded RPM", "%.0f", commandedRPM);
        telemetry.addData("Actual RPM", "%.0f", actualRPM);
        telemetry.addData("Error", "%.2f", error);
        telemetry.addLine("------------------------------");
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", P);
        telemetry.addData("Tuning F", "%.4f (D-Pad L/R)", F);
        telemetry.addData("Tuning D", "%.4f (Trigger L/R)", D);
        telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);
        telemetry.update();
    }

    @Override
    public void stop() {
        coast();
    }

    // Turn off the velocity controller and cut power so the flywheel spins down freely.
    // (setVelocity(0) or setPower(0) in RUN_USING_ENCODER would actively brake it.)
    private void coast() {
        flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelMotor.setPower(0);
    }

    private void applyPIDF() {
        PIDFCoefficients pidf = new PIDFCoefficients(P, 0, D, F);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }
}