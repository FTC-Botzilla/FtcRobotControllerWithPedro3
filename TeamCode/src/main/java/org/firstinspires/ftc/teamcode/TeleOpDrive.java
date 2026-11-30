package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/*
 * Controls:
 *   Left stick Y   - forward / backward
 *   Left stick X   - strafe left / right
 *   Right stick X  - rotate
 *   Right bumper   - hold for slow mode (30% speed)
 */
@TeleOp(name = "TeleOpDrive", group = "Drive")
public class TeleOpDrive extends LinearOpMode {

    private DcMotor leftFront, rightFront, leftBack, rightBack;

    private static final double SLOW_MODE_SCALE = 0.3;

    @Override
    public void runOpMode() {
        // Hardware setup
        leftFront  = hardwareMap.get(DcMotor.class, "left_front_motor");
        rightFront = hardwareMap.get(DcMotor.class, "right_front_motor");
        leftBack   = hardwareMap.get(DcMotor.class, "left_back_motor");
        rightBack  = hardwareMap.get(DcMotor.class, "right_back_motor");

        // Left side is usually reversed on mecanum drivetrains.
        // If the robot drives wrong, flip these directions.
        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        // Brake when the sticks are released so the robot stops quickly
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // No encoders needed for plain TeleOp driving
        setRunMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addData("Status", "Initialized");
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

            setPower(lf, lb, rf, rb, scale);

            telemetry.addData("Slow mode", gamepad1.right_bumper ? "ON" : "OFF");
            telemetry.addData("LF / RF", "%.2f / %.2f", lf * scale, rf * scale);
            telemetry.addData("LB / RB", "%.2f / %.2f", lb * scale, rb * scale);
            telemetry.update();
        }
    }

    private void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        leftFront.setZeroPowerBehavior(behavior);
        rightFront.setZeroPowerBehavior(behavior);
        leftBack.setZeroPowerBehavior(behavior);
        rightBack.setZeroPowerBehavior(behavior);
    }

    private void setRunMode(DcMotor.RunMode mode) {
        leftFront.setMode(mode);
        rightFront.setMode(mode);
        leftBack.setMode(mode);
        rightBack.setMode(mode);
    }

    private void setPower(double lf, double lb, double rb, double rf, double scale) {
        leftFront.setPower(lf * scale);
        rightFront.setPower(rf * scale);
        leftBack.setPower(lb * scale);
        rightBack.setPower(rb * scale);
    }
}