package org.firstinspires.ftc.teamcode.Pedro;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Pedro.CBSubsystems.FlowerBar;
import org.firstinspires.ftc.teamcode.Pedro.CBSubsystems.Intake;
import org.firstinspires.ftc.teamcode.Pedro.CBSubsystems.Launchers;

@Autonomous
public class TestAutoCB extends OpMode {
    private Follower follower;
    private Intake intake;
    private Launchers launchers;
    private FlowerBar flowerBar;
    private final PoseFactory p = PoseFactory.degrees(); //set all poses
    private final Pose startPose = p.of(56, 9, 180);
    private final Pose flower1Pose = p.of(28, 48, 180);
    private final Pose flower1IntakePose = p.of(17.3, 48, 180);
    private final Pose flower1ResetPose = p.of(21, 48, 180);
    private final Pose farLaunchPose = p.of(30, 128, 44);
    private final Pose CP1 = p.of(28.3, 108.33, 90);
    private final Pose flower2Pose = p.of(48, 115, 90);
    private final Pose flower2IntakePose = p.of(50, 126.2, 90);
    private final Pose flower2ResetPose = p.of(50, 122, 90);
    private final Pose parkPose = p.of(16, 125, 0);

    //define paths (ONLY drivetrain movement!!)
    private Path goFlower1(){
        return line(startPose, flower1Pose).constant(startPose)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0)
                );
    }
    private Path goIntakeFlower1(){
        return line(flower1Pose, flower1IntakePose).constant(flower1Pose)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.6)
                );
    }
    private Path goRetryFlower1(){
        Path retryOut = Paths.line(flower1IntakePose, flower1ResetPose).constant(flower1Pose);
        Path retryIn = Paths.line(flower1ResetPose, flower1IntakePose).constant(flower1Pose);
        return Paths.path(retryOut, retryIn)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.6)
                );
    }
    private Path goOutFlower1(){
        return line(flower1IntakePose, flower1Pose).constant(flower1Pose)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0)
                );
    }
    private Path goSecondLaunch(){
        return line(flower1IntakePose, farLaunchPose).linear(flower1IntakePose, farLaunchPose)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0)
                );
    }
    private Path goFlower2(){
        return curve(farLaunchPose, CP1, flower2Pose).linear(farLaunchPose, flower2Pose)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0)
                );
    }

    private Path goIntakeFlower2(){
        return line(flower2Pose, flower2IntakePose).constant(flower2Pose)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.6)
                );
    }
    private Path goRetryFlower2(){
        Path retryOut = Paths.line(flower2IntakePose, flower2ResetPose).constant(flower2Pose);
        Path retryIn = Paths.line(flower2ResetPose, flower2IntakePose).constant(flower2Pose);
        return Paths.path(retryOut, retryIn)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.6)
                );
    }
    private Path goOutFlower2(){
        return line(flower2IntakePose, flower2Pose).constant(flower2Pose)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0)
                );
    }
    private Path goThirdLaunch(){
        return line(flower2Pose, farLaunchPose).linear(flower2Pose, farLaunchPose)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0)
                );
    }
    private Path goPark(){
        return line(farLaunchPose, parkPose).linear(farLaunchPose, parkPose)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0)
                );
    }

    //define commands (movement AND subsystem action)
    private Command flower1(){
        return parallel(
            follow(follower, goFlower1()),
            flowerBar.flowerBarDown()
        );
    }
    private Command intakeFlower1(){
        return parallel(
                follow(follower, goIntakeFlower1()),
                intake.intakeSeconds(2.3)
        );
    }
    private Command retryFlower1(){
        return parallel(
                follow(follower, goRetryFlower1()),
                intake.intakeSeconds(2.3)
        );
    }
    private Command outFlower1(){
        return sequential(
                follow(follower, goOutFlower1()),
                flowerBar.flowerBarUp()
        );
    }
    private Command secondLaunch(){
        return sequential(
                follow(follower, goSecondLaunch()),
                launchers.pollenLaunchSeconds(2.5, 2350)
        );
    }
    private Command flower2(){
        return parallel(
                follow(follower, goFlower2()),
                flowerBar.flowerBarDown()
        );
    }
    private Command intakeFlower2(){
        return parallel(
                follow(follower, goIntakeFlower2()),
                intake.intakeSeconds(2.3)
        );
    }
    private Command retryFlower2(){
        return parallel(
                follow(follower, goRetryFlower2()),
                intake.intakeSeconds(2.3)
        );
    }
    private Command outFlower2(){
        return sequential(
                follow(follower, goOutFlower2()),
                flowerBar.flowerBarUp()
        );
    }
    private Command thirdLaunch(){
        return sequential(
                follow(follower, goThirdLaunch()),
                launchers.pollenLaunchSeconds(2.5, 2350)
        );
    }
    private Command park(){
        return sequential(
                follow(follower, goPark())
        );
    }


    //condense everything together into one singular executable command
    private Command autoRoutine(){
        return sequential(
            launchers.pollenLaunchSeconds(2.5, 2305),
                flower1(),
                intakeFlower1(),
                retryFlower1(),
                outFlower1(),
                secondLaunch(),
                flower2(),
                intakeFlower2(),
                retryFlower2(),
                outFlower2(),
                thirdLaunch(),
                park()
        );
    }

    @Override
    public void init(){
        Scheduler.reset(); //reset any previously scheduled commands on init

        //init all hardware for drivetrain + subsystems
        follower = Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        launchers = new Launchers(hardwareMap);
        flowerBar = new FlowerBar(hardwareMap);

        //set the start pose and update the follower to include that start pose
        follower.setPose(startPose);
        follower.update();

        launchers.initGates();
        flowerBar.initFlower();
    }


    //schedule any commands you want to run in your auto
    @Override
    public void start(){
        schedule(
                autoRoutine()
        );
    }

    //continuously update the follower and execute your commands as the auto runs
    @Override
    public void loop(){
        follower.update();
        Scheduler.execute();
    }
}
