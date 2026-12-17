package org.firstinspires.ftc.teamcode.CustomBot.TeleOps;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.CustomBot.StateMachines.CBFlowerBarSM;
import org.firstinspires.ftc.teamcode.CustomBot.StateMachines.CBIntakeSM;
import org.firstinspires.ftc.teamcode.CustomBot.StateMachines.CBNectarLauncherSM;
import org.firstinspires.ftc.teamcode.CustomBot.StateMachines.CBPollenLauncherSM;
import org.firstinspires.ftc.teamcode.Pedro.Constants;
import org.firstinspires.ftc.teamcode.TeleOp.OpModeStorage;

@TeleOp
public class CBTeleOpLLADPP_SLTest extends OpMode {

    //////////////////////// INTEGRATING HARDWARE NOT IN STATE MACHINES /////////////////////////////////////
    private Limelight3A limelight;
    private Follower follower; // Pedro Pathing movement

    //////////////////////// INTEGRATING STATE MACHINES INTO TELEOP /////////////////////////////////////
    private final CBIntakeSM intake = new CBIntakeSM();
    private final CBFlowerBarSM flowerBar = new CBFlowerBarSM();
    private final CBNectarLauncherSM nectarLauncher = new CBNectarLauncherSM();
    private final CBPollenLauncherSM pollenLauncher = new CBPollenLauncherSM();

    ////////////////////////////// VARIABLES FOR TELEOP ///////////////////////////////////////////////
    private final ElapsedTime runtime = new ElapsedTime();

    private double powerMultiplier = 0.8;
    private double currentAngle = 0;
    private double baselauncherRPM = 0;

    ////////////////////////////////////// VARIABLES FOR AutoDrive Pedro Pathing /////////////////////////////////////
    private static final double STICK_CANCEL = 0.3; // Threshold for cancelling auto-drive
    private boolean autoDriving = false;
    private boolean launchOnArrival = false;

    private final PoseFactory p = PoseFactory.degrees();
    private final Pose Launch_Spot_AR = p.of(27.2+1+3+1, 17.3+4+1, 145);//add 90 degrees because the launchers are not the front of the robot, but instead on the side so i think 90 degrees is right
    private final Pose Launch_Spot_FR = p.of(20.8, 47.3+6-3-0.5, 270); // for the right flowe0023.r
    private final Pose Launch_Spot_AL = p.of(34.1, 130.5, 35); // for the left angular launcher
    private final Pose Launch_Spot_FL = p.of(47.8-4.5+8, 117.7-5+8, 180); // for the left flower
    private final Pose center = p.of(72, 72, 0); // for the left flower
    private final Pose startPose = p.of(9.5, 13, 0);
    ///////////////////////// VARIABLES FOR LIMELIGHT DETECTION ///////////////////////////////////////
    private static final int PIPELINE = 3;
    private static final double ALLIANCE = 1.0;
    private static final double CAMERA_PITCH_DEG = 35;

    /////////////////////////////// APRILTAG CLUSTER INFORMATION /////////////////////////////////////
    private double clusterID = -1;
    private double tagCount = 0;
    private double clusterBearing = 0;
    private double openingBearing = 0;
    private double range = 0;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        limelight = hardwareMap.get(Limelight3A.class, "Limelight");
        limelight.pipelineSwitch(PIPELINE);

        // INITIALIZE STATE MACHINES
        nectarLauncher.init(hardwareMap);
        pollenLauncher.init(hardwareMap);
        intake.init(hardwareMap);
        flowerBar.init(hardwareMap);

        // Set initial states for robot
        flowerBar.setState(CBFlowerBarSM.MotorState.UP);
    }

    @Override
    public void init_loop() {
        follower.update();
        Pose currentPose = follower.pose();

        String pipelineColor = "Unknown";

        if (PIPELINE == 2) {
            pipelineColor = "Blue";
        } else if (PIPELINE == 3) {
            pipelineColor = "Red";
        }

        telemetry.addData("Status", "Initialized");
        telemetry.addLine("Limelight found");
        telemetry.addData("Pipeline Color", pipelineColor);
        telemetry.addLine("Pedro initialized");
        telemetry.addData("X (in)", currentPose.x());
        telemetry.addData("Y (in)", currentPose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(currentPose.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setHeading(OpModeStorage.autonomousEndHeading);
        follower.update();

        boolean switched = limelight.pipelineSwitch(PIPELINE);

        limelight.updatePythonInputs(new double[] {
                ALLIANCE, CAMERA_PITCH_DEG,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        });
        limelight.start();

        runtime.reset();
        currentAngle = OpModeStorage.autonomousEndHeading;

        telemetry.addData("Pipeline switch accepted", switched);
        telemetry.addData("Expected pipeline slot", PIPELINE);
        telemetry.addData("Current Heading", currentAngle);
        telemetry.update();
    }

    @Override
    public void loop() {
        // update pedropathing
        follower.update();

        //Read Limelight before move() so openingBearing is fresh for auto-align
        LLResult result = limelight.getLatestResult();

        clusterID = -1;
        tagCount = 0;
        clusterBearing = 0;
        openingBearing = 0;
        range = 0;

        //getting information from limelight via python script
        if (result != null && result.getPythonOutput() != null
                && result.getPythonOutput().length >= 9) {

            double[] python = result.getPythonOutput();

            clusterID = python[0];
            tagCount = python[1];
            range = python[2];
            clusterBearing = python[3];
            openingBearing = python[8];

            boolean targetVisible = clusterID >= 0 && tagCount > 0;

            if (targetVisible) {
                telemetry.addData("HIVE Opening Offset", "%.2f degrees", openingBearing);
            } else {
                telemetry.addLine("No Cluster Detected");
            }
        } else {
            telemetry.addLine("No output");
        }

//////////////////////////////////////////// MOVE & PERIPHERAL EXECUTION ////////////////////////////////////
        move();
        peripheral();
/////// Luancher controls - should be moved to peripherl move?
        if (gamepad2.xWasPressed()) {
            if (nectarLauncher.isRunning() || pollenLauncher.isRunning()) {
                nectarLauncher.spinDown();
                pollenLauncher.spinDown();
            } else {
                nectarLauncher.hiveRevUp();
                pollenLauncher.revUp();
            }
        }
        if (gamepad2.leftTriggerWasPressed()) {
            nectarLauncher.HiveLaunchPressed();
        }
        if (gamepad2.aWasPressed()) {
            nectarLauncher.FlowerRevPressed();
        }
        if (gamepad2.bWasPressed()) {
            nectarLauncher.FlowerLaunchPressed();
        }
        if (gamepad2.rightTriggerWasPressed()) {
            pollenLauncher.launchPressed();
        }


        ////////////////////////////////// TELEMETRY //////////////////////////////////////
        Pose currentPose = follower.pose();
        telemetry.addData("Auto-Driving", autoDriving);
        telemetry.addData("X (in)", "%.2f", currentPose.x());
        telemetry.addData("Y (in)", "%.2f", currentPose.y());
        telemetry.addData("Heading (deg)", "%.2f", Math.toDegrees(currentPose.heading()));

        telemetry.addData("Pipeline", PIPELINE);
        telemetry.addData("Cluster ID", clusterID);
        telemetry.addData("Tags Seen", tagCount);
        telemetry.addData("Cluster Bearing", "%.2f degrees", clusterBearing);
        telemetry.addData("HIVE Opening Bearing", "%.2f degrees", openingBearing);
        telemetry.addData("Range to Cluster", "%.2f inches", range);

        telemetry.addData("Nectar Launcher State", nectarLauncher.getLaunchState());
        telemetry.addData("Nectar Launcher RPM", nectarLauncher.getRPM());
        telemetry.addData("Pollen Launcher State", pollenLauncher.getLaunchState());
        telemetry.addData("Pollen Launcher RPM", pollenLauncher.getRPM());
        telemetry.addData("FlowerBar State", flowerBar.getState());

        telemetry.update();
    }

////////////////////////////////////////////////////////////////// MOVE METHOD ////////////////////////////////////////////////////////////////////////
    public void move() {

        ///////////////////////// BASIC MOVEMENT /////////////////////////
        double forward = -gamepad1.left_stick_y;
        double lateral = -gamepad1.left_stick_x * 1.1; // Negated for right strafe; 1.1x strafe compensation
        double turn;

        ///////////////////////// AUTO ALIGN /////////////////////////
        boolean targetVisible = clusterID >= 0 && tagCount > 0;
        boolean autoAlignActive = gamepad1.a && targetVisible; // Hold A to auto-align with Limelight

        if (autoAlignActive) {
            telemetry.addData("Horizontal Offset (Yaw)", openingBearing);
            double kP_turn = 0.035;
            turn = clamp(kP_turn * openingBearing, -0.725, 0.725);
        } else {
            // Manual rotation control (negated so right stick turns clockwise)
            turn = -gamepad1.right_stick_x;
        }

        ///////////////////////// AUTO DRIVE /////////////////////////
        // Press Y once to auto-drive to Launch_Spot_A
        if (gamepad1.dpadRightWasPressed()) {
            Pose here = follower.pose();
            follower.follow(Paths.line(here, Launch_Spot_AR).linear(here, Launch_Spot_AR));
            autoDriving = true;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            Pose here = follower.pose();
            follower.follow(Paths.line(here, Launch_Spot_AL).linear(here, Launch_Spot_AL));
            autoDriving = true;
        }
        if (gamepad1.xWasPressed()) {
            Pose here = follower.pose();
            follower.follow(Paths.line(here, Launch_Spot_FL).linear(here, Launch_Spot_FL));
            autoDriving = true;
        }
        if (gamepad1.bWasPressed()) {
            Pose here = follower.pose();
            follower.follow(Paths.line(here, Launch_Spot_FR).linear(here, Launch_Spot_FR));
            autoDriving = true;
        }
        if (gamepad1.yWasPressed()) {
            Pose here = follower.pose();
            follower.follow(Paths.line(here, center).linear(here, center));
            autoDriving = true;
        }

        boolean sticksMoved = Math.abs(gamepad1.left_stick_x) > STICK_CANCEL
                || Math.abs(gamepad1.right_stick_x) > STICK_CANCEL
                || Math.abs(gamepad1.left_stick_y) > STICK_CANCEL;

        // Cancel auto-drive if driver moves sticks OR path finishes
        if (autoDriving && (sticksMoved || !follower.isBusy())) {
            autoDriving = false;
        }


        ///////////////////////// MANUAL DRIVE - DRIVER ORIENTED /////////////////////////

        // Manual field-centric driving when not auto-driving
        if (!autoDriving) {
            // Triggers control drive speed so bumpers stay dedicated to Intake/Outtake
            if (gamepad1.left_trigger > 0.5) {
                powerMultiplier = 1.0; // Fast mode
            } else if (gamepad1.right_trigger > 0.5) {
                powerMultiplier = 0.4; // Slow mode
            } else {
                powerMultiplier = 0.8; // Normal mode
            }

            forward *= powerMultiplier;
            lateral *= powerMultiplier;
            turn *= powerMultiplier;

            DrivePowers powers = ManualDrive.fieldCentric(
                    forward,
                    lateral,
                    turn,
                    follower.pose().heading()
            );

            follower.manual(powers);
        }
    }

    ///////////////////////// PERIPHERAL SEQUENCE //////////////////////////
    public void peripheral() {

        ///////// INTAKE LOGIC //////////
        if (gamepad1.right_bumper) {
            intake.setState(CBIntakeSM.MotorState.INTAKE);
        } else if (gamepad1.left_bumper) {
            intake.setState(CBIntakeSM.MotorState.OUTTAKE);
        } else {
            intake.setState(CBIntakeSM.MotorState.IDLE);
        }

        ///////// POLLEN LAUNCHER LOGIC //////////
        if (gamepad2.x) {
            baselauncherRPM = 2450;
        }


        //////// NECTAR LAUNCHER LOGIC ////////////





        ///////// FLOWER ARM LOGIC //////////
        if (gamepad1.dpad_up) {
            flowerBar.setState(CBFlowerBarSM.MotorState.UP);
        }
        if (gamepad1.dpad_down) {
            flowerBar.setState(CBFlowerBarSM.MotorState.DOWN);
        }
        if (flowerBar.getState() == CBFlowerBarSM.MotorState.DOWN) {
            intake.setState(CBIntakeSM.MotorState.INTAKE);
        }

        nectarLauncher.update();
        pollenLauncher.update();
        flowerBar.update();
        intake.update();
    }

    @Override
    public void stop() {
        intake.stop();
        limelight.stop();
    }

    // Helper clamp method for rotation correction
    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
