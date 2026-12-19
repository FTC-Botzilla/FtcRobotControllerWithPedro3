package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, driveConfig),
                new Foresight(foresightConfig)
        );
    }
    public static class DcMotorConstants{
        public static double TICKS_PER_REV = 537.7; //please confirm
        public static double TURRET_GEAR_RATIO = 2.25;

    }
    public static class TurretTargets {
        public static double[] center = {72, 72};

        public static double [][] Targets = {{60,60}, {60,84}};


    }
    public static class AprilTagVals{
        public static final int[] Red1 = {34, 35,36,37};
        public static final int[] Red2 = {30, 31, 32,33};
        public static final int[] Blue1 = {42, 43, 44, 45};
        public static final int[] Blue2 = {38, 39, 40, 41};
    }
    public static class PowerConstants {
        public static final double INTAKE_POWER = 1.0;
        public static final double TRANSFER_POWER = 0.95;
        public static final double OUTTAKE_POWER = 0.95;
    }

    public static MecanumConfig driveConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("left_front_motor");
                c.backLeftName.set("left_back_motor");
                c.frontRightName.set("right_front_motor");
                c.backRightName.set("right_back_motor");

                c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);

                c.manualBrakeMode.set(true);
            }
    );

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-3.869444479153851);
        c.yPodOffset.set(0.7481782267412801);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.336678396491182);
                Controller secondaryTranslationalForward = Controller.proportional(0.1243936712910519);
                Controller primaryTranslationalLateral = Controller.proportional(0.62017605078407);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2291384793554369);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013269635113273899));
                c.brake.set(Controller.proportionalFeedforward(0.011279189846282813));

                c.headingFeedback.set(Controller.proportional(7.842900921998637));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05317858160221632, 0.005769007757515405));

                c.linearBrakeCoefficients.set(Matrix.diag(0.12136415306410017, 0.059478405028124515));
                c.quadraticBrakeCoefficients.set(Matrix.diag(5.818909072506312E-4, 0.0014516366442835272));

                c.maxAchievableForwardVelocity.set(59.36248860748863);
                c.maxAchievableStrafeVelocity.set(60.06991632412062);
                c.naturalForwardDeceleration.set(41.52906403815796);
                c.naturalStrafeDeceleration.set(78.02806779079141);
            }
    );
}