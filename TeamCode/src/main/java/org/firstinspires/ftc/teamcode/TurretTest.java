package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "TurretTest")
public class TurretTest extends LinearOpMode {
    static final double MOTOR_TICKS_PER_REV = 537.7;  // set for your motor
    static final double TURRET_GEAR_RATIO   = 2.25;    // set for your turret
    static final double TICKS_PER_DEGREE = MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO / 360.0;

    @Override
    public void runOpMode() {
        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        waitForStart();
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < 10) {
            double sec = timer.seconds();
            int target;
            if (sec < 3)      target = 0;
            else if (sec < 6) target = (int)(90 * TICKS_PER_DEGREE);
            else if (sec < 9) target = (int)(-90 * TICKS_PER_DEGREE);
            else              target = 0;

            turret.setTargetPosition(target);
            turret.setPower(0.5);   // start lower than 1.0 while testing

            telemetry.addData("target", target);
            telemetry.addData("position", turret.getCurrentPosition());
            telemetry.addData("busy", turret.isBusy());
            telemetry.addData("current (A)", turret.getCurrent(CurrentUnit.AMPS));
            telemetry.update();
        }
    }
}