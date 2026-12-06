package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

/*
 * Controls:
 *   Left stick change in y-axis   - forward / backward
 *   Left stick change in x-axis   - strafe left / right
 *   Right stick change in x-axis  - rotate
 *   Right bumper   - hold for slow mode (30% speed)
 */

@TeleOp(name = "TeleOpDrive", group = "Drive")
public class TeleOpDrive extends LinearOpMode {
    private static final double SLOW_MODE_SCALE = 0.3;

    @Override
    public void runOpMode() {
        DcMotor leftFront, rightFront, leftBack, rightBack;

        leftFront  = hardwareMap.get(DcMotor.class, "left_front_motor");
        rightFront = hardwareMap.get(DcMotor.class, "right_front_motor");
        leftBack   = hardwareMap.get(DcMotor.class, "left_back_motor");
        rightBack  = hardwareMap.get(DcMotor.class, "right_back_motor");

        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addData("Status", "Initialized");
        telemetry.addLine("Waiting for Start...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Gamepad Y is negative when pushed forward, so invert it
            double drive  = -gamepad1.left_stick_y;
            double strafe =  gamepad1.left_stick_x;
            double turn   =  gamepad1.right_stick_x;

            // Mecanum math
            double lf = drive + strafe + turn;
            double rf = drive - strafe - turn;
            double lb = drive - strafe + turn;
            double rb = drive + strafe - turn;

            // Normalize so no value exceeds 1.0 (keeps the driving ratios intact)
            double max = Math.max(1.0,
                    Math.max(Math.max(Math.abs(lf), Math.abs(rf)),
                            Math.max(Math.abs(lb), Math.abs(rb))));
            lf /= max;
            rf /= max;
            lb /= max;
            rb /= max;

            // Slow mode
            double scale = gamepad1.right_bumper ? SLOW_MODE_SCALE : 1.0;

            leftFront.setPower(lf * scale);
            rightFront.setPower(rf * scale);
            leftBack.setPower(lb * scale);
            rightBack.setPower(rb * scale);

            telemetry.addData("Slow mode", gamepad1.right_bumper ? "ON" : "OFF");
            telemetry.addData("LF", "%.2f", lf * scale);
            telemetry.addData("RF", "%.2f", rf * scale);
            telemetry.addData("LB", "%.2f", lb * scale);
            telemetry.addData("RB", "%.2f", rb * scale);
            telemetry.update();
        }
    }
}
