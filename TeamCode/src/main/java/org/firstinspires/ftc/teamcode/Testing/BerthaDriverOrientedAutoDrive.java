package org.firstinspires.ftc.teamcode.Testing;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Bertha Pedro Drive Test and Auto Drive", group = "Bertha")
public class BerthaDriverOrientedAutoDrive extends OpMode {

//    public DcMotor rearLeft = null;
//    public DcMotor rearRight = null;
//    public DcMotor frontLeft = null;
//    public DcMotor frontRight = null;

    //GoBildaPinpointDriver odo; // Declare OpMode member for the Odometry Computer


    private ElapsedTime runtime = new ElapsedTime();

//    double frontLeftV;
//    double rearLeftV;
//    double frontRightV;
//    double rearRightV;
//
//    double forward;
//    double right;
//    double clockwise;
//
//    double denominator;
//    double temp;
//    double side;

    double currentAngle;

//    double baselauncherRPM = 0;

    private Follower follower;

    // This variable scales the joystick power.
    // A value of 1.0 means full power.
    private double powerMultiplier = 1.0;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose Launch_Spot = p.of(55, 8, 270);
    private static final double Stick_cancel = 0.3; //for cancelling the autodrive
    private boolean autoDriving = false;
    private boolean prevA = false;
    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        telemetry.addLine("Pedro initialized");
        telemetry.addLine("Press INIT, then PLAY to begin.");
        telemetry.update();
        telemetry.addData("Status", "Initialized");
        telemetry.update();



    }
    @Override
    public void init_loop() {

    }

    @Override
    public void start() {
        currentAngle = 0;
        runtime.reset();
        //odo.resetPosAndIMU();
        //check whether auto saved a position
        if (OpModeStorage.autoPoseSaved == true){

            OpModeStorage.autonomousEndHeading = follower.pose().heading();

            telemetry.addLine("Using Auto Ending Position");
        }
        else{
            //if no auto position was saved, start at field origin (audience left corner)
            follower.setPose(new Pose(0,0,0));

            telemetry.addLine("No Auto position found. Starting at 0,0,0");
        }
        telemetry.update();
    }

    @Override
    public void loop() {
        //odo.update(GoBildaPinpointDriver.ReadData.ONLY_UPDATE_HEADING);

        currentAngle = Math.toDegrees(follower.pose().heading()); // or use follower.pose().heading() if already in degrees
        telemetry.addData("Heading", currentAngle);

        follower.update();

        //setting up a button to be toggle
        boolean aPressed = gamepad1.a && !prevA;
        prevA = gamepad1.a;

        boolean sticksMoved = Math.abs(gamepad1.left_stick_x) > Stick_cancel || Math.abs(gamepad1.right_stick_x) > Stick_cancel || Math.abs(gamepad1.left_stick_y) > Stick_cancel;

        if (aPressed) {
            Pose here = follower.pose();
            follower.follow(Paths.line(here, Launch_Spot).linear(here, Launch_Spot));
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
                powerMultiplier = 1.0;
            } else if (gamepad1.right_bumper) {//slow mode
                powerMultiplier = 0.4;
            } else {
                powerMultiplier = 0.8;//normal  q
            }

            //Getting joystick readings (Gamepad 1)
            double forward = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x * 1.1; //1.1 multiplier on lateral movement for strafe adjustment
            double turn = -gamepad1.right_stick_x;


            //Applying speed multipliers
            forward *= powerMultiplier;
            lateral *= powerMultiplier;
            turn *= powerMultiplier;


            // Utilize Pedro's ManualDrive.fieldCentric()
            // ManualDrive.fieldCentric() uses the robot's current heading to convert our joystick commands into the correct drivetrain commands.
            // follower.pose().heading() gives Pedro's current heading, which comes from the Pinpoint localization system.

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

        /////////////////////////move sequence//////////////////////////

    }
} //end of opmode






