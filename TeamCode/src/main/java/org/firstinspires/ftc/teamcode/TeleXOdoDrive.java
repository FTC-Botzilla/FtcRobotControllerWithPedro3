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

    DcMotor intake, control, outtake, turret;
    boolean teamIsRed = false;
    boolean intakeOn = false;
    boolean controlOn = false;
    boolean outtakeOn = false;
    boolean lastR1 = false;
    boolean lastL1 = false;
    boolean lastM1 = false;
    boolean lastRSB = false;

    double INTAKE_POWER = Constants.PowerConstants.INTAKE_POWER;
    double CONTROL_POWER = Constants.PowerConstants.CONTROL_POWER;
    double OUTTAKE_POWER = Constants.PowerConstants.OUTTAKE_POWER;


    @Override
    public void init() {
        Scheduler.reset();
        intake = hardwareMap.get(DcMotor.class, "intake"); // Port 3 (expansion hub)
        control = hardwareMap.get(DcMotor.class, "control"); // Port 2 (expansion hub)
        turret = hardwareMap.get(DcMotor.class, "turret"); // Port 1 (expansion hub)
        outtake = hardwareMap.get(DcMotor.class, "outtake"); // Port 0 (expansion hub)

        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose);

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        control.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setDirection(DcMotorSimple.Direction.FORWARD);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        control.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        control.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

    }

    public void start(){
        intake.setPower(0);
        turret.setPower(0);
        control.setPower(0);
        outtake.setPower(0);
    }
    @Override
    public void loop() {


        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x,
                follower.pose().heading()
        );
        follower.manual(powers);
        follower.update(); // required every loop

        boolean r1 = gamepad1.right_bumper;
        boolean l1 = gamepad1.left_bumper;
        boolean m1 = gamepad1.circle;
        boolean RSB = gamepad1.right_stick_button;

        intakeOn = intakeOn || (r1 && !lastR1); // Simplified from !intakeOn ? (r1 && !lastR1) : true;
        controlOn = controlOn || (m1 && !lastM1);
        outtakeOn = outtakeOn || (l1 && !lastL1);
        teamIsRed = teamIsRed || (RSB && !lastRSB);

        lastR1 = r1;
        lastL1 = l1;
        lastM1 = m1;
        lastRSB = RSB;

        intake.setPower(intakeOn ? INTAKE_POWER : 0.0);
        control.setPower(controlOn ? CONTROL_POWER: 0.0);
        outtake.setPower(outtakeOn ? OUTTAKE_POWER: 0.0);

        Pose currentPose = follower.pose();
        // Turret calculation (position the motor must be)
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

