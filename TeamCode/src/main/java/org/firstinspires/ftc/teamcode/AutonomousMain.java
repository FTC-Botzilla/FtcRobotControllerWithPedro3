package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Drive start -> interPose while the flywheel spins up, shoot the 4 preloaded POLLEN
 * from interPose, then drive to the loading zone and park.
 *
 * Runs as a state machine: each step starts exactly once, and the next step begins
 * when the current one finishes (or its safety timeout runs out).
 */
@Autonomous(name = "AutonomousMain")
public class AutonomousMain extends OpMode {

    // ---------- Tunables ----------
    static final double SPIN_UP_SEC     = 2.0;   // minimum flywheel spin-up before feeding
    static final double SHOOT_SEC       = 3.0;   // how long intake + transfer feed balls
    static final double PATH_TIMEOUT_SEC = 6.0;  // give up on a path if it takes longer than this
    static final boolean AIM_TURRET     = true;  // aim turret at the target while shooting
    static final double TURRET_POWER    = 0.8;
    static final double TURRET_MIN_DEG  = -90;   // same limits as TeleXOdoDrive
    static final double TURRET_MAX_DEG  = 90;

    double[] turretTarget = Constants.TurretTargets.Targets[0];

    // ---------- Poses (inches; headings in degrees via the factory) ----------
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = OpModeStorage.autonomousStartPose2;
    private final Pose interPose = p.of(24, 24, 90);
    private final Pose parkPose  = OpModeStorage.autonomousLoadingPose;

    // Heading turns from each path's own start pose to its own end pose.
    private Path toInterPath() { return line(startPose, interPose).linear(startPose, interPose); }
    private Path toParkPath()  { return line(interPose, parkPose).linear(interPose, parkPose); }

    // ---------- Hardware ----------
    private Follower follower;
    private DcMotor intake, transfer, flywheel, turret;
    private final double ticksPerDeg = Constants.DcMotorConstants.TICKS_PER_REV
            * Constants.DcMotorConstants.TURRET_GEAR_RATIO / 360.0;

    // ---------- State machine ----------
    private enum State { DRIVE_TO_INTER, SHOOT, DRIVE_TO_PARK, DONE }
    private State state = State.SHOOT;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();

    @Override
    public void init() {
        // Read all hub sensors/encoders in one message per loop (faster, steadier loop).
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        intake   = hardwareMap.get(DcMotor.class, "intake");   // Port 3 (expansion hub)
        transfer = hardwareMap.get(DcMotor.class, "transfer"); // Port 2 (expansion hub)
        turret   = hardwareMap.get(DcMotor.class, "turret");   // Port 1 (expansion hub)
        flywheel = hardwareMap.get(DcMotor.class, "flywheel"); // Port 0 (expansion hub)

        for (DcMotor m : new DcMotor[]{intake, transfer, turret, flywheel}) {
            m.setDirection(DcMotorSimple.Direction.FORWARD);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Turret must point straight ahead at INIT: this position becomes 0 degrees.
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setTargetPosition(0);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        // Create the follower ONCE, then tell it where the robot really sits.
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        telemetry.addLine("Ready. Place robot at autonomousStartPose2, turret facing forward.");
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        flywheel.setPower(Constants.PowerConstants.OUTTAKE_POWER); // spin up while driving
        follower.follow(toInterPath());                             // scheduled exactly once
        setState(State.SHOOT);
    }

    public void addTelemetryLine(String msg){
        telemetry.log().add("%.1fs  %s", matchTimer.seconds(), msg);
        //telemetry.update();
    }

    @Override
    public void loop() {
        follower.update();   // odometry + path following, every loop

        switch (state) {
            case DRIVE_TO_INTER:
                flywheel.setPower(Constants.PowerConstants.OUTTAKE_POWER);
                aimTurret(turretTarget);                         // track the target as the robot moves
                boolean arrived = follower.atParametricEnd()
                        || stateTimer.seconds() >= PATH_TIMEOUT_SEC;
                boolean spunUp = matchTimer.seconds() >= SPIN_UP_SEC;
                if (arrived && spunUp) {
                    follower.hold(interPose);        // stay put while shooting
                    setState(State.DRIVE_TO_PARK);
                    addTelemetryLine("State set to SHOT");
                }
                break;

            case SHOOT:
                flywheel.setPower(Constants.PowerConstants.OUTTAKE_POWER);
                intake.setPower(Constants.PowerConstants.INTAKE_POWER);
                transfer.setPower(Constants.PowerConstants.TRANSFER_POWER);
                aimTurret(turretTarget);
                if (stateTimer.seconds() >= SHOOT_SEC) {
                    stopShooter();
                    setTurretDeg(0);                 // stow turret before driving
                    follower.follow(toParkPath());   // scheduled exactly once
                    setState(State.DRIVE_TO_INTER);
                    addTelemetryLine("State set to DRIVE TO PARK");
                }
                break;

            case DRIVE_TO_PARK:
                if (follower.atParametricEnd() || stateTimer.seconds() >= PATH_TIMEOUT_SEC) {
                    follower.hold(parkPose);         // stay parked in the loading zone
                    setState(State.DONE);
                    addTelemetryLine("State set to DONE");
                }
                break;

            case DONE:
                break;
        }

        Pose pose = follower.pose();
        telemetry.addData("State", state);
        telemetry.addData("Match time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Pose (x, y, h°)", "(%.1f, %.1f, %.1f)",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Turret ticks", turret.getCurrentPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        stopShooter();
        turret.setPower(0);
        // Hand the real end position to TeleOp (TeleXOdoDrive reads this in start()).
        OpModeStorage.autonomousEndPose = follower.pose();
    }

    // ---------- Helpers ----------
    private void setState(State next) {
        state = next;
        stateTimer.reset();
    }

    private void stopShooter() {
        flywheel.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
    }

    /** Same aiming math as TeleXOdoDrive: point the turret at TurretTargets.Red1. */
    private void aimTurret(double[] target) {
        if (!AIM_TURRET) { setTurretDeg(0); return; }
        Pose pose = follower.pose();
        double fieldAngleDeg = Math.toDegrees(Math.atan2(target[1] - pose.y(), target[0] - pose.x()));
        double desiredDeg = fieldAngleDeg - Math.toDegrees(pose.heading());

        double currentDeg = turret.getCurrentPosition() / ticksPerDeg;
        double diff = ((desiredDeg - currentDeg + 180) % 360 + 360) % 360 - 180; // shortest way round
        setTurretDeg(currentDeg + diff);
    }

    private void setTurretDeg(double deg) {
        deg = Math.max(TURRET_MIN_DEG, Math.min(TURRET_MAX_DEG, deg));
        turret.setTargetPosition((int) Math.round(deg * ticksPerDeg));
        turret.setPower(TURRET_POWER);
    }
}
