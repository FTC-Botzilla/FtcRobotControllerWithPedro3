package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Drivetrain test: forward -> backward -> left -> right -> spin 360, then stop.
 *
 * Every move is measured from the robot's start pose, in the robot's own frame
 * (forward = the way it faces at start, left = 90 degrees counter-clockwise from that).
 * Use it to check odometry, drive directions, and path-following tuning.
 *
 * Runs as a state machine: each step starts exactly once, and the next step begins
 * when the current one finishes (or its safety timeout runs out).
 */
@Autonomous(name = "TestAutoOp")
public class TestAutoOp extends OpMode {

    // ---------- Tunables ----------
    static final double MOVE_DIST_IN     = 24.0;  // how far each straight move goes (inches)
    static final double SPIN_DEG         = 360.0; // how far the final spin turns (counter-clockwise)
    static final double SPIN_STEP_DEG    = 90.0;  // spin is done as hold-heading steps of this size
    static final double HEADING_TOL_DEG  = 5.0;   // a spin step is done when heading is within this
    static final double SPIN_STEP_TIMEOUT_SEC = 2.0; // give up on one spin step after this long
    static final double PATH_TIMEOUT_SEC = 6.0;   // give up on a path if it takes longer than this
    static final double SETTLE_SEC       = 0.5;   // pause between moves so the robot stops fully

    // ---------- Poses (inches; headings in degrees via the factory) ----------
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(72, 72, 0);   // change to wherever you place the robot

    // Unit vectors for "forward" and "left" in field coordinates, from the start heading.
    private final double fwdX  =  Math.cos(startPose.heading());
    private final double fwdY  =  Math.sin(startPose.heading());
    private final double leftX = -Math.sin(startPose.heading());
    private final double leftY =  Math.cos(startPose.heading());

    private final double startHeadingDeg = Math.toDegrees(startPose.heading());

    /** Pose offset from the start pose by (forward, left) inches, keeping the start heading. */
    private Pose offset(double forward, double left) {
        return p.of(startPose.x() + fwdX * forward + leftX * left,
                startPose.y() + fwdY * forward + leftY * left,
                startHeadingDeg);
    }

    private final Pose forwardPose = offset(MOVE_DIST_IN, 0);
    private final Pose leftPose    = offset(0, MOVE_DIST_IN);
    private final Pose rightPose   = offset(0, -MOVE_DIST_IN);

    // Heading holds constant on every straight move (same heading at start and end).
    private Path toForwardPath()  { return line(startPose,   forwardPose).linear(startPose,   forwardPose); }
    private Path toBackwardPath() { return line(forwardPose, startPose  ).linear(forwardPose, startPose);   }
    private Path toLeftPath()     { return line(startPose,   leftPose   ).linear(startPose,   leftPose);    }
    private Path toRightPath()    { return line(leftPose,    rightPose  ).linear(leftPose,    rightPose);   }
    private Path backToStartPath(){ return line(rightPose,   startPose  ).linear(rightPose,   startPose);   }

    // ---------- Hardware ----------
    private Follower follower;

    // ---------- State machine ----------
    private enum State {
        FORWARD, BACKWARD, SETTLE_AT_START,   // forward and back
        LEFT, RIGHT, RETURN_TO_START,         // left, then across to the right, then home
        SPIN, DONE
    }
    private State state = State.FORWARD;
    private State afterSettle = State.LEFT;
    private int spinStep = 0;   // which 90-degree step of the spin we are on (1-based once spinning)
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();

    @Override
    public void init() {
        // Read all hub sensors/encoders in one message per loop (faster, steadier loop).
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // Create the follower ONCE, then tell it where the robot really sits.
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        telemetry.addLine("Ready. Place robot at startPose with " + MOVE_DIST_IN + " in clear on every side.");
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        beginState(State.FORWARD);
    }

    public void addTelemetryLine(String msg) {
        telemetry.log().add("%.1fs  %s", matchTimer.seconds(), msg);
    }

    @Override
    public void loop() {
        follower.update();   // odometry + path following, every loop

        switch (state) {
            case FORWARD:
                if (pathFinished()) { beginState(State.BACKWARD); }
                break;

            case BACKWARD:
                if (pathFinished()) {
                    afterSettle = State.LEFT;
                    beginState(State.SETTLE_AT_START);
                }
                break;

            case SETTLE_AT_START:
                if (stateTimer.seconds() >= SETTLE_SEC) { beginState(afterSettle); }
                break;

            case LEFT:
                if (pathFinished()) { beginState(State.RIGHT); }
                break;

            case RIGHT:
                if (pathFinished()) { beginState(State.RETURN_TO_START); }
                break;

            case RETURN_TO_START:
                if (pathFinished()) {
                    afterSettle = State.SPIN;
                    beginState(State.SETTLE_AT_START);
                }
                break;

            case SPIN:
                if (spinStepFinished()) {
                    if (spinStep * SPIN_STEP_DEG >= SPIN_DEG) {
                        follower.hold(startPose);        // spin complete: face the start heading
                        beginState(State.DONE);
                    } else {
                        startSpinStep(spinStep + 1);     // next 90 degrees
                    }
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
        telemetry.update();
    }

    @Override
    public void stop() {
        // Hand the real end position to TeleOp (same hand-off as AutonomousMain).
        OpModeStorage.autonomousEndPose = follower.pose();
    }

    // ---------- Helpers ----------

    /** Enter a state and schedule that state's movement exactly once. */
    private void beginState(State next) {
        state = next;
        stateTimer.reset();
        addTelemetryLine("State set to " + next);

        switch (next) {
            case FORWARD:         follower.follow(toForwardPath());   break;
            case BACKWARD:        follower.follow(toBackwardPath());  break;
            case LEFT:            follower.follow(toLeftPath());      break;
            case RIGHT:           follower.follow(toRightPath());     break;
            case RETURN_TO_START: follower.follow(backToStartPath()); break;
            case SPIN:            startSpinStep(1);                   break;
            case SETTLE_AT_START: follower.hold(startPose);           break;
            case DONE:            break;
        }
    }

    /** Hold position but aim the heading (SPIN_STEP_DEG * step) counter-clockwise of the start heading. */
    private void startSpinStep(int step) {
        spinStep = step;
        stateTimer.reset();   // each step gets its own timeout
        double targetDeg = startHeadingDeg + SPIN_STEP_DEG * step;
        follower.hold(p.of(startPose.x(), startPose.y(), targetDeg));
    }

    private boolean spinStepFinished() {
        double targetDeg = startHeadingDeg + SPIN_STEP_DEG * spinStep;
        double currentDeg = Math.toDegrees(follower.pose().heading());
        double errDeg = ((targetDeg - currentDeg + 180) % 360 + 360) % 360 - 180; // wrapped to +-180
        return Math.abs(errDeg) <= HEADING_TOL_DEG
                || stateTimer.seconds() >= SPIN_STEP_TIMEOUT_SEC;
    }

    private boolean pathFinished() {
        return follower.atParametricEnd() || stateTimer.seconds() >= PATH_TIMEOUT_SEC;
    }
}