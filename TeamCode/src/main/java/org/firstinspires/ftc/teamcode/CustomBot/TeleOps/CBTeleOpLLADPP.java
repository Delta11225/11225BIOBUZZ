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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.CustomBot.StateMachines.CBFlowerBarSM;
import org.firstinspires.ftc.teamcode.CustomBot.StateMachines.CBIntakeSM;
import org.firstinspires.ftc.teamcode.CustomBot.StateMachines.CBNectarLauncherSM;
import org.firstinspires.ftc.teamcode.CustomBot.StateMachines.CBPollenLauncherSM;
import org.firstinspires.ftc.teamcode.Pedro.Constants;
import org.firstinspires.ftc.teamcode.TeleOp.Testing.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.TeleOp.OpModeStorage;


@TeleOp
public class CBTeleOpLLADPP extends OpMode {

////////////////////////INTEGRATING HARDWARE NOT IN STATE MACHINES/////////////////////////////////////
    public DcMotor rearLeft = null;
    public DcMotor rearRight = null;
    public DcMotor frontLeft = null;
    public DcMotor frontRight = null;

    GoBildaPinpointDriver odo; // Declare OpMode member for the Odometry Computer

    private Limelight3A limelight;

////////////////////////INTEGRATING STATE MACHINES INTO TELEOP/////////////////////////////////////
    private final CBIntakeSM intake = new CBIntakeSM();
    private final CBFlowerBarSM flowerBar = new CBFlowerBarSM();
    private final CBNectarLauncherSM nectarLauncher = new CBNectarLauncherSM();
    private final CBPollenLauncherSM pollenLauncher = new CBPollenLauncherSM();

///////////////////////// VARIABLES FOR TELEOP ///////////////////////////////////////


    private ElapsedTime runtime = new ElapsedTime();
    double forward;
    double right;
    double clockwise;

    double powerMultiplier = 0.7;
    double powerMultiplierAD = 1.0;

    double currentAngle;

    double baselauncherRPM = 0;


    //////////////////////////////////////VARIABLES FOR AutoDrivePedroPathing/////////////////////////////////////
    private static final double Stick_cancel = 0.3; //for cancelling the autodrive
    private boolean autoDriving = false;
    private boolean prevA = false;

    private Follower follower; //forPedroPathing

    /////////////////////////////////AUTO DRIVE+ PEDRO PATHING SET UP////////////////////////////////////
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose Launch_Spot_A = p.of(55, 8, 270);
    //public static final double Stick_cancel = 0.3; //for cancelling the autodrive
    //private boolean autoDriving = false;
    //private boolean prevA = false;

    ///////////////////////// VARIABLES FOR LIMELIGHT DETECTION ///////////////////////////////////////
    private static final int PIPELINE = 2;
    private static final double ALLIANCE = 0.0;
    private static final double CAMERA_PITCH_DEG = 35;
    private static final int CLUSTER_ID = 0;
    private static final int NUM_TAGS = 1;
    private static final int RANGE = 2;
    private static final int BEARING = 3;
    private static final int HEIGHT = 4;
    private static final int ELEVATION = 5;
    private static final int STICKER_PITCH = 6;
    private static final int ROLL = 7;


    /////////////////////////////// APRILTAG CLUSTER INFORMATION ///////////////////////////////

    // Base ID of the detected cluster. -1 means no cluster detected.
    private double clusterID = -1;

    // Number of AprilTags currently visible.
    private double tagCount = 0;

    // Bearing to the AprilTag cluster center.
    private double clusterBearing = 0;

    // Bearing to the predicted HIVE opening center.
    // This is the value used to control the camera motor.
    private double openingBearing = 0;

    // Horizontal floor distance to the AprilTag cluster center, in inches.
    private double range = 0;



    @Override
    public void init() {

        //follower=Constants.create(hardwareMap);
        follower = Constants.create(hardwareMap);
//        odo = hardwareMap.get(GoBildaPinpointDriver.class,"pinpoint");
//
//        odo.setOffsets(32.5, -37.5, DistanceUnit.MM); //TODO @PIERSON WE NEED UPDATED VALUES
//
//        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD); //TODO @PIERSON WE NEED UPDATED VALUES
//
//        //odo.recalibrateIMU();
//        odo.resetPosAndIMU();

        limelight = hardwareMap.get(Limelight3A.class, "Limelight");

        limelight.pipelineSwitch(PIPELINE);


//        rearLeft = hardwareMap.dcMotor.get("lr");
//        rearLeft.setDirection(DcMotor.Direction.REVERSE);
//
//        frontLeft = hardwareMap.dcMotor.get("lf");
//        frontLeft.setDirection(DcMotor.Direction.REVERSE);
//
//        frontRight = hardwareMap.dcMotor.get("rf");
//        frontRight.setDirection(DcMotor.Direction.FORWARD);
//
//        rearRight = hardwareMap.dcMotor.get("rr");
//        rearRight.setDirection(DcMotor.Direction.FORWARD);

//        follower = Constants.create(hardwareMap);

//        rearRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        rearLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
//        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

//        //SET DRIVE MOTORS TO START AT 0
//        frontLeft.setPower(0);
//        frontRight.setPower(0);
//        rearLeft.setPower(0);
//        rearRight.setPower(0);

        //INITIALIZE STATE MACHINES
        nectarLauncher.init(hardwareMap);
        pollenLauncher.init(hardwareMap);
        intake.init(hardwareMap);
        flowerBar.init(hardwareMap);


        //set initial states for robot
        flowerBar.setState(CBFlowerBarSM.MotorState.UP);


        telemetry.addData("Status", "Initialized");
        telemetry.addData("X offset", odo.getXOffset(DistanceUnit.MM));
        telemetry.addData("Y offset", odo.getYOffset(DistanceUnit.MM));
        telemetry.addData("Device Version Number:", odo.getDeviceVersion());
        telemetry.addData("Heading Scalar", odo.getYawScalar());
        telemetry.addLine("Limelight found");
        telemetry.addData("Pipeline", PIPELINE);
        telemetry.addLine("Pedro initialized");
        telemetry.addLine("Press INIT, then PLAY to begin.");
        telemetry.update();

    }
    @Override
    public void init_loop() {

    }

    @Override
    public void start() {
        follower.setHeading(OpModeStorage.autonomousEndHeading);
        follower.update();

        boolean switched = limelight.pipelineSwitch(PIPELINE);



        limelight.updatePythonInputs(new double[] {
                0.0, CAMERA_PITCH_DEG,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        });

        limelight.start();
        limelight.updatePythonInputs(new double[]{ALLIANCE, CAMERA_PITCH_DEG});

        currentAngle = 0;
        runtime.reset();
        odo.resetPosAndIMU();

        //Getting stored endpose heading to intialize driver ortiented controls correctly.
        currentAngle = OpModeStorage.autonomousEndHeading;

        telemetry.addData("Pipeline switch accepted", switched);
        telemetry.addData("Expected pipeline slot", PIPELINE);
        telemetry.addData("Current Heading",currentAngle);
        telemetry.update();
    }

    @Override
    public void loop() {
        odo.update(GoBildaPinpointDriver.ReadData.ONLY_UPDATE_HEADING);


        Pose2D pos = odo.getPosition();
        telemetry.addData("Heading", pos.getHeading(AngleUnit.DEGREES));

        currentAngle =pos.getHeading(AngleUnit.DEGREES);
        move();
        peripheral();


        LLResult result = limelight.getLatestResult();

        clusterID = -1;
        tagCount = 0;
        clusterBearing = 0;
        openingBearing = 0;
        range = 0;

        // Check that a result exists and Python returned at least nine values.
        if (result != null && result.getPythonOutput() != null
                && result.getPythonOutput().length >= 9) {

            // Store the Python output.
            double[] python = result.getPythonOutput();

            // Read the cluster information.
            clusterID = python[0];
            tagCount = python[1];
            range = python[2];

            // Original bearing to the AprilTag cluster center.
            clusterBearing = python[3];

            // New bearing to the predicted HIVE opening center.
            // This is the bearing we want the camera to track.
            openingBearing = python[8];

            // A target is visible if a valid cluster ID and at least one tag are detected.
            boolean targetVisible = clusterID >= 0 && tagCount > 0;

            if (targetVisible) {

                ////////////////////// DETERMINE OFFSET //////////////////////
                telemetry.addData("HIVE Opening Offset", "%.2f degrees", openingBearing);

            }

            else {
                // No recognized cluster is visible.
                telemetry.addLine("No Cluster Detected");
            }
        }

        else {
            // No valid Python output.
            telemetry.addLine("No output");
        }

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
        follower.update();
    }

    /////////////////////////move sequence//////////////////////////
    public void move() {

        double theta = Math.toRadians(currentAngle);

        telemetry.addData("CurrentAngle", currentAngle);
        telemetry.addData("Theta", theta);

        //Orientation set for robot facing away from driver
        forward = -gamepad1.left_stick_y; //left joystick up
        right = gamepad1.left_stick_x * 1.1; //left joystick right, adjusting for strafe
        //clockwise = gamepad1.right_stick_x; //right joystick right (up on FTC Dashboard)
        //Checking to see if correct april tag for alliance color is visible
        boolean targetVisible = clusterID >= 0 && tagCount > 0;
        boolean autoAlignActive = gamepad1.a && targetVisible;

        //code to auto align is active based on boolean settings above
        if (autoAlignActive) {

            telemetry.addData("Horizontal Offset (Yaw)", openingBearing);

            double kP_turn = 0.025; //what rate ur turning
            clockwise = clamp(-kP_turn * openingBearing, -0.725, 0.725);

        } else {
            //manual rotation contol (a button NOT pressed OR no april tag detected)
            clockwise = gamepad1.right_stick_x;
        }

        /////////////////AutoDrive/////////////////////////////////////////////
        boolean dpadPressed = gamepad1.a && !prevA;
        prevA = gamepad1.dpad_right;

        boolean sticksMoved = Math.abs(gamepad1.left_stick_x) > Stick_cancel || Math.abs(gamepad1.right_stick_x) > Stick_cancel || Math.abs(gamepad1.left_stick_y) > Stick_cancel;

        if (dpadPressed) {
            Pose here = follower.pose();
            follower.follow(Paths.line(here, Launch_Spot_A).linear(here, Launch_Spot_A));
            autoDriving = true;
        }
        // 2. Cancel auto-drive if sticks move OR if the path finishes
        if (autoDriving && (sticksMoved || !follower.isBusy())) {
            autoDriving = false;
        }

        if (autoDriving && sticksMoved) {
            autoDriving = false;
        }
        //Handling Power Multipliers - Speed Modes
        if (!autoDriving) {
            if (gamepad1.left_bumper) {//fast mode
                powerMultiplierAD = 1.0;
            } else if (gamepad1.right_bumper) {//slow mode
                powerMultiplierAD = 0.4;
            } else {
                powerMultiplierAD = 0.8;//normal  q
            }

            double forward = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x * 1.1; //1.1 multiplier on lateral movement for strafe adjustment
            double turn = gamepad1.right_stick_x;


            //Applying speed multipliers
            forward *= powerMultiplierAD;
            lateral *= powerMultiplierAD;
            turn *= powerMultiplierAD;

            //add speed control here

            if (gamepad1.circle) {
                powerMultiplier = .8;//FAST MODE
            } else if (gamepad1.cross) {
                powerMultiplier = .3; //SLOW MODE
            } else {
                powerMultiplier = 1; //NORMAL MODE
            }
            DrivePowers powers = ManualDrive.fieldCentric(
                    forward,
                    lateral,
                    turn,
                    follower.pose().heading()
            );
            // Send Drive Commands to Pedro. Pedro calculates the appropriate drivetrain output
            // This tells Pedro what we want the robot to do.It does not directly set individual motor powers.
            follower.manual(powers);
        }
    }
        /////end of move////////
    public void peripheral() {
        boolean launcherRPM = gamepad1.x;

        /////////INTAKE LOGIC//////////
        if(gamepad1.right_bumper) {
            intake.setState(CBIntakeSM.MotorState.INTAKE);
        }
        else if(gamepad1.left_bumper){
            intake.setState(CBIntakeSM.MotorState.OUTTAKE);
        }
        else{
            intake.setState(CBIntakeSM.MotorState.IDLE);
        }

        ///////////LAUNCHER LOGIC//////////
        if(launcherRPM){
            baselauncherRPM = 2450;
            //launcher.setLauncherState(BerthaLauncherSMPIDF.LauncherState.REVVING_UP);

        }

        /////////FLOWER ARM LOGIC/////////
        if(gamepad2.dpad_up){
            flowerBar.setState(CBFlowerBarSM.MotorState.UP);
        }
        if(gamepad2.dpad_down){
            flowerBar.setState(CBFlowerBarSM.MotorState.DOWN);

        }
        if(flowerBar.getState()==CBFlowerBarSM.MotorState.DOWN){
            intake.setState(CBIntakeSM.MotorState.INTAKE);
        }
        nectarLauncher.update();
        pollenLauncher.update();
        flowerBar.update();
        intake.update();
    }/////end of peripheral move////////

    public void stop(){
        intake.stop();
        limelight.stop();
    }
    //Helper clamp method for rotation correction
    private double clamp (double value, double min, double max){
        return Math.max(min, Math.min(max, value));
    }

}
