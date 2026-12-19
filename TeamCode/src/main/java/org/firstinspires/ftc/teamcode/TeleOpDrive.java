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
 *   Right trigger (R2)            - hold for slow mode (30% speed)
 *   R1 (right bumper)             - toggle intake on / off
 *   L1 (left bumper)              - toggle outtake flywheel on / off
 *   M1 (right back paddle)        - toggle transfer on / off
 *                                   (M1 must stay mapped to Circle on the REV gamepad)
 */

@TeleOp(name = "TeleOpDrive", group = "Drive")
public class TeleOpDrive extends LinearOpMode {
    private static final double SLOW_MODE_SCALE = 0.3;

    // Motor power when each mechanism is toggled on (negative = reverse)
    private static final double INTAKE_POWER   = 1.0;
    private static double FLYWHEEL_POWER = .85;
    private static final double TRANSFER_POWER = 1.0;

    @Override
    public void runOpMode() {
        DcMotor leftFront, rightFront, leftBack, rightBack;
        DcMotor intake, flywheel, transfer;

        leftFront  = hardwareMap.get(DcMotor.class, "left_front_motor");
        rightFront = hardwareMap.get(DcMotor.class, "right_front_motor");
        leftBack   = hardwareMap.get(DcMotor.class, "left_back_motor");
        rightBack  = hardwareMap.get(DcMotor.class, "right_back_motor");

        // These names must match the names in your Driver Hub robot configuration:
        //   "intake"   -> Expansion Hub port 3
        //   "flywheel" -> port 0
        //   "transfer" -> port 2
        intake   = hardwareMap.get(DcMotor.class, "intake");
        flywheel = hardwareMap.get(DcMotor.class, "flywheel");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        // Flip any of these to REVERSE if a mechanism spins the wrong way
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // let the flywheel coast down
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Toggle state (on/off) and last-loop button state for rising-edge detection
        boolean intakeOn = false;
        boolean flywheelOn = false;
        boolean transferOn = false;
        boolean lastR1 = false;
        boolean lastL1 = false;
        boolean lastM1 = false;
        boolean lastDDown = false;
        boolean lastDUp = false;

        telemetry.addData("Status", "Initialized");
        telemetry.addLine("Waiting for Start...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Gamepad Y is negative when pushed forward, so invert it
            double drive  = gamepad1.left_stick_y;
            double strafe =  -gamepad1.left_stick_x;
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

            // Slow mode (hold right trigger / R2; R1 is now the intake toggle)
            boolean slowMode = gamepad1.right_trigger > 0.5;
            double scale = slowMode ? SLOW_MODE_SCALE : 1.0;

            leftFront.setPower(lf * scale);
            rightFront.setPower(rf * scale);
            leftBack.setPower(lb * scale);
            rightBack.setPower(rb * scale);

            // Toggles: flip state only on the press (button went from up to down)
            boolean r1 = gamepad1.right_bumper;  // R1
            boolean l1 = gamepad1.left_bumper;   // L1
            boolean m1 = gamepad1.a ;        // M1 paddle (mapped to Circle on the REV gamepad)
            boolean dd = gamepad1.dpad_down;
            boolean du = gamepad1.dpad_up;

            if (m1){
                telemetry.addLine("M1 pressed");
            }

            if (r1 && !lastR1) intakeOn = !intakeOn;
            if (l1 && !lastL1) flywheelOn = !flywheelOn;
            if (m1 && !lastM1) transferOn = !transferOn;
            if (dd && !lastDDown) FLYWHEEL_POWER = FLYWHEEL_POWER - 0.01;
            if (du && !lastDUp) FLYWHEEL_POWER = FLYWHEEL_POWER + 0.01;

            lastR1 = r1;
            lastL1 = l1;
            lastM1 = m1;
            lastDDown = dd;
            lastDUp = du;

            intake.setPower(intakeOn ? INTAKE_POWER : 0.0);
            flywheel.setPower(flywheelOn ? FLYWHEEL_POWER : 0.0);
            transfer.setPower(transferOn ? TRANSFER_POWER : 0.0);

            telemetry.addData("Slow mode", slowMode ? "ON" : "OFF");
            telemetry.addData("Intake (R1)", intakeOn ? "ON" : "OFF");
            telemetry.addData("Flywheel (L1)", flywheelOn ? "ON" : "OFF");
            telemetry.addData("Shooting Power", FLYWHEEL_POWER*100);
            telemetry.addData("Transfer (M1)", transferOn ? "ON" : "OFF");
            telemetry.addData("LF", "%.2f", lf * scale);
            telemetry.addData("RF", "%.2f", rf * scale);
            telemetry.addData("LB", "%.2f", lb * scale);
            telemetry.addData("RB", "%.2f", rb * scale);
            telemetry.update();
        }
    }
}