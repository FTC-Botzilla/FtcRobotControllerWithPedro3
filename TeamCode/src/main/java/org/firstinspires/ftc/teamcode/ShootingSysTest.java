package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "ShootingSysTest")
public class ShootingSysTest extends LinearOpMode{
    ElapsedTime timer = new ElapsedTime();

    public void runOpMode(){
        DcMotor intake, control, turret, outtake;

        // intake = hardwareMap.get(DcMotor.class, "intake"); // Port 3 (expansion hub)
        control = hardwareMap.get(DcMotor.class, "control"); // Port 2 (expansion hub)
        // turret = hardwareMap.get(DcMotor.class, "turret"); // Port 1 (expansion hub)
        outtake = hardwareMap.get(DcMotor.class, "outtake"); // Port 0 (expansion hub)

        // intake.setDirection(DcMotorSimple.Direction.FORWARD);
        control.setDirection(DcMotorSimple.Direction.REVERSE);
        // turret.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setDirection(DcMotorSimple.Direction.FORWARD);

        // intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        control.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        control.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        waitForStart();
        timer.reset();
        double sec = timer.seconds();
        while(opModeIsActive() && sec < 10){
            sec = timer.seconds();
            //intake.setPower(.5);
            if (sec < 1){
                control.setPower(1);
                outtake.setPower(1);
            }
            /*else if (sec < 2){
                //intake.setPower(0);
            }
            else if (sec < 3){
                //turret.setTargetPosition(90);
            }
            else if (sec < 4){
                outtake.setPower(.7);
            }
            else if (sec < 5){
                outtake.setPower(0);
            }
            else if (sec < 6){
                //turret.setTargetPosition(-90);
            }
            else if (sec < 7){
                outtake.setPower(.7);
            }
            else if (sec < 8){
                outtake.setPower(0);
            }
            else if (sec < 9){
                //turret.setTargetPosition(0);
                control.setPower(0);
            }
            */
        }
    }

}
