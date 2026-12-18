package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "TeleXOdoDrive")
public class TeleXOdoDrive extends OpMode{
    private Follower follower;

    double [] turretTarget = Constants.TurretTargets.center;
    double thetaT = 0.0;

    DcMotor intake, transfer, flywheel, turret;
    boolean teamIsRed = false;
    boolean intakeOn = false;
    boolean transferOn = false;
    boolean flywheelOn = false;
    boolean lastR1 = false;
    boolean lastL1 = false;
    boolean lastM1 = false;
    boolean lastRSB = false;

    double INTAKE_POWER = Constants.PowerConstants.INTAKE_POWER;
    double TRANSFER_POWER = Constants.PowerConstants.TRANSFER_POWER;
    double FLYWHEEL_POWER = Constants.PowerConstants.OUTTAKE_POWER;


    @Override
    public void init() {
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

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        follower = Constants.create(hardwareMap);
        telemetry.addData("follower null?", follower == null);
    }

    public void start(){
        intake.setPower(0);
        turret.setPower(0);
        transfer.setPower(0);
        flywheel.setPower(0);

        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
    }
    @Override
    public void loop() {


        DrivePowers powers = ManualDrive.fieldCentric(
                gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                gamepad1.right_stick_x,
                follower.pose().heading()
        );
        follower.manual(powers);
        follower.update(); // required every loop

        

        boolean r1 = gamepad1.right_bumper;
        boolean l1 = gamepad1.left_bumper;
        boolean m1 = gamepad1.circle;
        boolean RSB = gamepad1.right_stick_button;

        if (r1 && !lastR1) intakeOn = !intakeOn;
        if (l1 && !lastL1) flywheelOn = !flywheelOn;
        if (m1 && !lastM1) transferOn = !transferOn;

        lastR1 = r1;
        lastL1 = l1;
        lastM1 = m1;
        lastRSB = RSB;

        intake.setPower(intakeOn ? INTAKE_POWER : 0.0);
        transfer.setPower(transferOn ? TRANSFER_POWER: 0.0);
        flywheel.setPower(flywheelOn ? FLYWHEEL_POWER: 0.0);

        Pose currentPose = follower.pose();
        /* Turret calculation(current position
        */
        thetaT = turret.getCurrentPosition();

        double xR = currentPose.x();
        double yR = currentPose.y();

        double xt = turretTarget[0];
        double yt = turretTarget[1];

        double deltax = xt - xR;
        double deltay = yt - yR;

        double theta0 = Math.atan(deltay/deltax);
        theta0 = Math.toDegrees(theta0);

        if (deltax < 0){
            theta0 += 180;
        }

        else if (deltay < 0){
            theta0 += 360;
        }

        double thetaR = currentPose.heading();
        thetaR = Math.toDegrees(thetaR);

        thetaT += thetaR + thetaT - theta0;

        double v = thetaT * Constants.DcMotorConstants.TICKS_PER_REV * Constants.DcMotorConstants.TURRET_GEAR_RATIO;
        turret.setTargetPosition((int) (v));



        telemetry.addData("Team: ", teamIsRed? "Red":"Blue");
        telemetry.addData("(X,Y):", "(%.2f, %.2f)", currentPose.x(), currentPose.y());
    }

    public void stop(){
        turret.setTargetPosition(0);
        turret.setPower(0.5);
    }

}

