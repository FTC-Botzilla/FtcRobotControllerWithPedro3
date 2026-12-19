package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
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

    double [] turretTarget = Constants.TurretTargets.Red1;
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
    boolean lastDDown = false;
    boolean lastDUp = false;

    double TURRET_MIN_DEG = -90;
    double TURRET_MAX_DEG =90;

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
                -gamepad1.left_stick_y,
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
        boolean dd = gamepad1.dpad_down;
        boolean du = gamepad1.dpad_up;

        if (r1 && !lastR1) intakeOn = !intakeOn;
        if (l1 && !lastL1) flywheelOn = !flywheelOn;
        if (m1 && !lastM1) transferOn = !transferOn;
        if (dd && !lastDDown) FLYWHEEL_POWER = FLYWHEEL_POWER - 0.01;
        if (du && !lastDUp) FLYWHEEL_POWER = FLYWHEEL_POWER + 0.01;

        lastR1 = r1;
        lastL1 = l1;
        lastM1 = m1;
        lastRSB = RSB;
        lastDDown = dd;
        lastDUp = du;

        intake.setPower(intakeOn ? INTAKE_POWER : 0.0);
        transfer.setPower(transferOn ? TRANSFER_POWER: 0.0);
        flywheel.setPower(flywheelOn ? FLYWHEEL_POWER: 0.0);

        Pose currentPose = follower.pose();

        // 1. Field-frame angle from robot to target (degrees)
        double dx = turretTarget[0] - currentPose.x();
        double dy = turretTarget[1] - currentPose.y();
        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));

        // 2. Robot heading on the field (degrees)
        double headingDeg = Math.toDegrees(currentPose.heading());

        // 3. Desired turret angle relative to the robot
        double desiredDeg = fieldAngleDeg - headingDeg;

        // 4. Current turret angle from the encoder
        double ticksPerDeg = Constants.DcMotorConstants.TICKS_PER_REV
                * Constants.DcMotorConstants.TURRET_GEAR_RATIO / 360.0;
        double currentDeg = turret.getCurrentPosition() / ticksPerDeg;

        // 5. Pick the equivalent angle (desired + k*360) closest to the current one
        double diff = desiredDeg - currentDeg;
        diff = ((diff + 180) % 360 + 360) % 360 - 180;   // shortest signed difference
        double targetDeg = currentDeg + diff;

        // 6. Keep within physical limits (cables / hard stops)
        targetDeg = Math.max(TURRET_MIN_DEG, Math.min(TURRET_MAX_DEG, targetDeg));

        // 7. Command the motor
        turret.setTargetPosition((int) Math.round(targetDeg * ticksPerDeg));
        turret.setPower(0.8);   // <-- this is what was missing


        telemetry.addData("Team: ", teamIsRed? "Red":"Blue");
        telemetry.addData("(X,Y,H):", "(%.2f, %.2f, %.2f)", currentPose.x(), currentPose.y(),currentPose.heading());
        telemetry.addData("Intake (R1)", intakeOn ? "ON" : "OFF");
        telemetry.addData("Flywheel (L1)", flywheelOn ? "ON" : "OFF");
        telemetry.addData("Shooting Power", FLYWHEEL_POWER*100);
        telemetry.addData("Transfer (M1)", transferOn ? "ON" : "OFF");
        telemetry.addData("target", desiredDeg);
        telemetry.addData("position", turret.getCurrentPosition());
        telemetry.addData("busy", turret.isBusy());
        telemetry.update();
    }

    public void stop(){
        turret.setTargetPosition(0);
        turret.setPower(0.5);
    }

}

