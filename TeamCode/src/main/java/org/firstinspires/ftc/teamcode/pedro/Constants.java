package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing setup for the drivetrain, Pinpoint odometry, and the Foresight path follower.
 *
 * Every value here comes from a tuner. Run them from the Pedro tuning web page
 * (connect to the robot's Wi-Fi, then open http://192.168.43.1:10158) in this order:
 *
 * 1. Mecanum Tuner: paste its output over drivetrainConfig
 * 2. Pinpoint Tuner: paste its output over localizerConfig
 * 3. Foresight Tuner: paste its output over foresightConfig
 * 4. Tests: check Localization, then Line, Curve, and Hold
 *
 * Turtle Tracer exports import this class by name (org.firstinspires.ftc.teamcode.pedro.Constants),
 * so keep the package, class name, create(), and foresightConfig as they are.
 */
public class Constants {

    // Motor names must match the Robot Configuration on the Driver Station.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });


    // goBILDA Pinpoint computer with two goBILDA odometry pods.
    // Offsets are placeholders: the Pinpoint Tuner measures them.

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(5.759704469695805);
        c.yPodOffset.set(-1.446999527337983);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Foresight Tuner output.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.39653387333319773);
                Controller secondaryTranslationalForward = Controller.proportional(0.14650867061637948);
                Controller primaryTranslationalLateral = Controller.proportional(0.7138170606724366);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2637363303753216);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014150630140582241));
                c.brake.set(Controller.proportionalFeedforward(0.012028035619494904));

                c.headingFeedback.set(Controller.proportional(6.648520477451381));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06130056118866734, 0.006812672079395241));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10193234184554002, 0.1252927990193655));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002107555605432814, 3.4711781700753837E-4));

                c.maxAchievableForwardVelocity.set(69.37809057157155);
                c.maxAchievableStrafeVelocity.set(52.4467514789322);
                c.naturalForwardDeceleration.set(33.65355577573999);
                c.naturalStrafeDeceleration.set(70.22431404480531);
            }
    );

    public static Drivetrain drivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static Localizer localizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    public static Algorithm algorithm() {
        return new Foresight(foresightConfig);
    }

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
