package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class AutonomousMain extends OpMode{
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    DcMotor intake, transfer, flywheel, turret;
    private final Pose startPose = OpModeStorage.autonomousStartPose2;
    private final Pose interPose = new Pose(24, 24, 90);
    private final Pose park = OpModeStorage.autonomousLoadingPose;

    private Path interpath() {return line(startPose, interPose).linear(startPose, park);}
    private Path park() {
        return line(interPose, park).linear(startPose, park);
    }
    ElapsedTime timer = new ElapsedTime();

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);   // must match where the robot really sits

        Scheduler.reset();
        intake = hardwareMap.get(DcMotor.class, "intake"); // Port 3 (expansion hub)
        transfer = hardwareMap.get(DcMotor.class, "transfer"); // Port 2 (expansion hub)
        turret = hardwareMap.get(DcMotor.class, "turret"); // Port 1 (expansion hub)
        flywheel = hardwareMap.get(DcMotor.class, "flywheel"); // Port 0 (expansion hub)


        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        follower = Constants.create(hardwareMap);

    }

    @Override
    public void start() {
        schedule(follow(follower, park()));
        timer.reset();

    }

    @Override
    public void loop() {
        double sec = timer.seconds();
        if (sec <= 2) {
            flywheel.setPower(.85);
        }
        else if (sec <= 5){
            intake.setPower(1.0);
            transfer.setPower(1.0);
        }
        else if (sec <= 10) {schedule(follow(follower,interpath()));}
        else if (sec <= 15) {schedule(follow(follower, park()));}

        follower.update();
        Scheduler.execute();

    }

    @Override
    public void stop(){
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
