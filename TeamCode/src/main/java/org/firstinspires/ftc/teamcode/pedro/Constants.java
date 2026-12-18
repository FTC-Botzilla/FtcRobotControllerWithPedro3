package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);
        return null;
    }
    public static class DcMotorConstants{
        public static double TICKS_PER_REV = 537.7; //please confirm
        public static double TURRET_GEAR_RATIO = 2.25;

    }
    public static class TurretTargets {
        public static double[] center = {72, 72};
        public static double[] Red1, Red2, Blue1, Blue2;
    }
    public static class AprilTagVals{
        public static final int[] Red1 = {34, 35,36,37};
        public static final int[] Red2 = {30, 31, 32,33};
        public static final int[] Blue1 = {42, 43, 44, 45};
        public static final int[] Blue2 = {38, 39, 40, 41};
    }
    public static class PowerConstants {
        public static final double INTAKE_POWER = 0.7;
        public static final double TRANSFER_POWER = 0.7;
        public static final double OUTTAKE_POWER = 0.7;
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
}