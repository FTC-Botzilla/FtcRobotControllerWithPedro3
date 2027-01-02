package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
// import com.qualcomm.robotcore.hardware.DcMotor;
// import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Constants.AutoPaths;

@Autonomous(name = "Full Auto")
public class AutoFull extends OpMode {

    // ---------- Tunables ----------
    static final double SPIN_UP_SEC       = 2.0;  // flywheel spin-up before the first shot
    static final double SETTLE_SEC        = 0.3;  // hold still before feeding
    static final double SHOOT_SEC         = 2.0;  // feed time, long enough for 4 balls
    static final double PICKUP_SETTLE_SEC = 0.4;  // keep intaking at the end of a pickup
    static final double PATH_TIMEOUT_SEC  = 5.0;
    static final double CYCLE_SEC         = 8.0;  // estimate for one more pickup + shot; measure it
    static final double PARK_SEC          = 2.0;  // estimate for the park drive; measure it
    // static final double TURRET_POWER      = 0.8;
    // static final double TURRET_MIN_DEG    = -180;
    // static final double TURRET_MAX_DEG    = 180;
    // static final double TURRET_ZERO_OFFSET_DEG = 0; // turret 0 faces the intake

    // ---------- Plan ----------
    private enum Type { DRIVE, PICKUP, SHOOT }
    private interface PathMaker { Path make(); }

    private static class Step {
        final Type type;
        final PathMaker path;    // null for SHOOT
        final Pose end;          // where the robot is when the step finishes
        final double[] target;   // turret target, or null to stow
        Step(Type type, PathMaker path, Pose end, double[] target) {
            this.type = type; this.path = path; this.end = end; this.target = target;
        }
    }

    private static Step drive(PathMaker path, Pose end) { return new Step(Type.DRIVE, path, end, null); }
    private static Step aimDrive(PathMaker path, Pose end, double[] t) { return new Step(Type.DRIVE, path, end, t); }
    private static Step pickup(PathMaker path, Pose end) { return new Step(Type.PICKUP, path, end, null); }
    private static Step shoot(Pose at, double[] t) { return new Step(Type.SHOOT, null, at, t); }

    private final double[] near = Constants.TurretTargets.Targets[0];
    private final double[] far  = Constants.TurretTargets.Targets[1];

    private final Step[] plan = {
            shoot(AutoPaths.START, near),                                      // 1
            pickup(AutoPaths::gardenPickup, AutoPaths.GARDEN_PICKUP),
            aimDrive(AutoPaths::gardenToShoot, AutoPaths.FAR_SHOOT, far),      // 3
            shoot(AutoPaths.FAR_SHOOT, far),                                   // 4
            drive(AutoPaths::toBottom, AutoPaths.BOTTOM_APPROACH),             // 5
            pickup(AutoPaths::bottomPickup, AutoPaths.BOTTOM_PICKUP),
            aimDrive(AutoPaths::bottomToShoot, AutoPaths.FAR_SHOOT, far),      // 6
            shoot(AutoPaths.FAR_SHOOT, far),                                   // 7
            drive(AutoPaths::toLeft, AutoPaths.LEFT_APPROACH),                 // 8
            pickup(AutoPaths::leftPickup, AutoPaths.LEFT_PICKUP),
            aimDrive(AutoPaths::leftToShoot, AutoPaths.FAR_SHOOT, far),
            shoot(AutoPaths.FAR_SHOOT, far),                                   // 9
            drive(AutoPaths::park, AutoPaths.PARK)                             // 10
    };
    private static final int BOTTOM_CYCLE = 4, LEFT_CYCLE = 8; // indexes into plan

    // ---------- Hardware ----------
    private Follower follower;
    // private DcMotor intake, transfer, flywheel, turret;
    // private final double ticksPerDeg = Constants.DcMotorConstants.TICKS_PER_REV
    //         * Constants.DcMotorConstants.TURRET_GEAR_RATIO / 360.0;

    // ---------- State ----------
    private int index = 0;
    private boolean done = false;
    private double arrivedAt = -1; // step time when a pickup path ended
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // intake   = hardwareMap.get(DcMotor.class, "intake");
        // transfer = hardwareMap.get(DcMotor.class, "transfer");
        // turret   = hardwareMap.get(DcMotor.class, "turret");
        // flywheel = hardwareMap.get(DcMotor.class, "flywheel");

        // for (DcMotor m : new DcMotor[]{intake, transfer, turret, flywheel}) {
        //     m.setDirection(DcMotorSimple.Direction.FORWARD);
        //     m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // }
        // intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // // The turret's position at INIT becomes 0 degrees.
        // turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        // turret.setTargetPosition(0);
        // turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        follower = Constants.create(hardwareMap);
        follower.setPose(AutoPaths.START);
    }

    @Override
    public void start() {
        matchTimer.reset();
        // flywheel.setPower(Constants.PowerConstants.OUTTAKE_POWER); // stays on all auto
        beginStep(0);
    }

    @Override
    public void loop() {
        follower.update();

        if (!done) runStep(plan[index]);

        Pose pose = follower.pose();
        telemetry.addData("Step", done ? "DONE" : index + " " + plan[index].type);
        telemetry.addData("Match time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Pose (x, y, h°)", "(%.1f, %.1f, %.1f)",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    private void runStep(Step step) {
        // if (step.target != null) aimTurret(step.target);
        // else setTurretDeg(0);

        double t = stepTimer.seconds();
        boolean arrived = step.type != Type.SHOOT
                && (follower.atParametricEnd() || t >= PATH_TIMEOUT_SEC);

        switch (step.type) {
            case DRIVE:
                if (arrived) nextStep();
                break;

            case PICKUP:
                if (arrived && arrivedAt < 0) {
                    arrivedAt = t;
                    follower.hold(step.end);
                }
                if (arrivedAt >= 0 && t - arrivedAt >= PICKUP_SETTLE_SEC) nextStep();
                break;

            case SHOOT:
                // Waits are kept so the drive timing matches the full auto.
                boolean ready = t >= SETTLE_SEC && matchTimer.seconds() >= SPIN_UP_SEC;
                if (!ready) {
                    stepTimerHold = t; // feed time starts once ready
                } else {
                    // intake.setPower(Constants.PowerConstants.INTAKE_POWER);
                    // transfer.setPower(Constants.PowerConstants.TRANSFER_POWER);
                    if (t - stepTimerHold >= SHOOT_SEC) nextStep();
                }
                break;
        }
    }

    private double stepTimerHold = 0;

    private void nextStep() {
        int next = index + 1;
        // Skip to park if there isn't time for another cycle.
        if ((next == BOTTOM_CYCLE || next == LEFT_CYCLE)
                && matchTimer.seconds() + CYCLE_SEC + PARK_SEC > 30) {
            next = plan.length - 1;
        }
        if (next >= plan.length) {
            done = true;
            // stopMotors();
            follower.hold(AutoPaths.PARK);
        } else {
            beginStep(next);
        }
    }

    private void beginStep(int i) {
        index = i;
        Step step = plan[i];
        stepTimer.reset();
        arrivedAt = -1;
        stepTimerHold = 0;

        // // Intake runs alone during pickups; SHOOT turns both on once ready.
        // intake.setPower(step.type == Type.PICKUP ? Constants.PowerConstants.INTAKE_POWER : 0);
        // transfer.setPower(0);

        if (step.type == Type.SHOOT) follower.hold(step.end);
        else follower.follow(step.path.make());
    }

    @Override
    public void stop() {
        // stopMotors();
        // turret.setPower(0);
        OpModeStorage.autonomousEndPose = follower.pose();
    }

    // private void stopMotors() {
    //     flywheel.setPower(0);
    //     intake.setPower(0);
    //     transfer.setPower(0);
    // }

    // private void aimTurret(double[] target) {
    //     Pose pose = follower.pose();
    //     double fieldAngleDeg = Math.toDegrees(Math.atan2(target[1] - pose.y(), target[0] - pose.x()));
    //     double desiredDeg = fieldAngleDeg - Math.toDegrees(pose.heading()) - TURRET_ZERO_OFFSET_DEG;
    //
    //     // Stay inside -180..180 so the wires never wrap past the limit.
    //     setTurretDeg(((desiredDeg + 180) % 360 + 360) % 360 - 180);
    // }

    // private void setTurretDeg(double deg) {
    //     deg = Math.max(TURRET_MIN_DEG, Math.min(TURRET_MAX_DEG, deg));
    //     turret.setTargetPosition((int) Math.round(deg * ticksPerDeg));
    //     turret.setPower(TURRET_POWER);
    // }
}