package org.firstinspires.ftc.teamcode;


import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;


@Autonomous(name = "April Tag Turret (270 Limit)", group = "Autonomous")
public class TurretAprilTag extends LinearOpMode {


    Limelight3A limelight;
    DcMotor turretMotor;


    // --- TUNING & HARDWARE CONSTANTS ---
    final double kP = 0.02;
    final double MAX_SPEED = 0.4;


    // IMPORTANT: Adjust these two numbers to match your exact motor and gear/belt ratio!
    // Common FTC motor ticks per rev: goBILDA 5202/5203 (312 RPM) = 537.7, REV HD Hex (40:1) = 1120
    final double MOTOR_TICKS_PER_REV = 537.7;
    // Example: If a 24-tooth gear drives a 120-tooth turret ring, gear ratio = 120.0 / 24.0 = 5.0
    final double GEAR_RATIO = 1.0;


    // 270 degrees total range = +/- 135 degrees from starting center
    final double MAX_ANGLE_DEGREES = 135.0;


    @Override
    public void runOpMode() {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        turretMotor = hardwareMap.get(DcMotor.class, "turret");


        // Reset encoder to 0 at startup (Make sure turret starts centered!)
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        limelight.pipelineSwitch(0);
        limelight.start();


        telemetry.addLine("Center turret before pressing Start!");
        telemetry.update();


        waitForStart();


        while (opModeIsActive()) {
            // Calculate current turret angle in degrees from starting position
            double ticksPerTurretDegree = (MOTOR_TICKS_PER_REV * GEAR_RATIO) / 360.0;
            double currentAngle = turretMotor.getCurrentPosition() / ticksPerTurretDegree;


            LLResult result = limelight.getLatestResult();
            double turretPower = 0;


            if (result != null && result.isValid()) {
                double tx = result.getTx();


                // NOTE: Change to -tx * kP if the turret turns away from the tag
                turretPower = tx * kP;
                turretPower = Range.clip(turretPower, -MAX_SPEED, MAX_SPEED);


                if (Math.abs(tx) < 1.0) {
                    turretPower = 0;
                }


                telemetry.addData("Status", "Tracking Tag");
                telemetry.addData("Tag Offset (tx)", "%.2f deg", tx);


                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    telemetry.addData("Tag ID", tag.getFiducialId());
                }
            } else {
                telemetry.addData("Status", "No Tag Detected");
            }


            // --- 270-DEGREE SOFT LIMIT PROTECTION ---
            // Assumes positive power increases encoder ticks (positive angle)
            if (currentAngle >= MAX_ANGLE_DEGREES && turretPower > 0) {
                turretPower = 0;
                telemetry.addData("LIMIT", "MAX RIGHT REACHED (+135 deg)");
            } else if (currentAngle <= -MAX_ANGLE_DEGREES && turretPower < 0) {
                turretPower = 0;
                telemetry.addData("LIMIT", "MAX LEFT REACHED (-135 deg)");
            }


            turretMotor.setPower(turretPower);


            telemetry.addData("Turret Angle", "%.1f deg", currentAngle);
            telemetry.addData("Turret Power", "%.2f", turretPower);
            telemetry.update();
        }


        turretMotor.setPower(0);
        limelight.stop();
    }
}