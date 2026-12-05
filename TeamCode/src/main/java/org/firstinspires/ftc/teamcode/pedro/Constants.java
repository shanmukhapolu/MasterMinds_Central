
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
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {

    // =========================================
    // DRIVETRAIN CONFIGURATION
    // =========================================

    public static final MecanumConfig drivetrainConfig =
            new MecanumConfig(c -> {

                // Motor hardware names
                c.frontLeftName.set("front_left");
                c.backLeftName.set("back_left");
                c.frontRightName.set("front_right");
                c.backRightName.set("back_right");

                // Motor directions
                c.frontLeftDirection.set(
                        DcMotorSimple.Direction.REVERSE);

                c.backLeftDirection.set(
                        DcMotorSimple.Direction.REVERSE);

                c.frontRightDirection.set(
                        DcMotorSimple.Direction.FORWARD);

                c.backRightDirection.set(
                        DcMotorSimple.Direction.FORWARD);

                // Brake mode
                c.manualBrakeMode.set(true);
            });


    // =========================================
    // PINPOINT LOCALIZER CONFIGURATION
    // =========================================

    public static final PinpointConfig localizerConfig =
            new PinpointConfig(c -> {

                c.name.set("pinpoint");

                c.podType.set(
                        GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
                );

                // Pod offsets (inches)
                c.xPodOffset.set(6.1023622);
                c.yPodOffset.set(-5.59055118);

                // Encoder directions
                c.xPodDirection.set(
                        GoBildaPinpointDriver.EncoderDirection.REVERSED
                );

                c.yPodDirection.set(
                        GoBildaPinpointDriver.EncoderDirection.FORWARD
                );

                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
            });


    // =========================================
    // FORESIGHT CONFIGURATION
    // =========================================
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.33240656301728827);
                Controller secondaryTranslationalForward = Controller.proportional(0.12281534296794085);
                Controller primaryTranslationalLateral = Controller.proportional(0.5693666145226903);
                Controller secondaryTranslationalLateral = Controller.proportional(0.21036575030999827);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013370771049272309));
                c.brake.set(Controller.proportionalFeedforward(0.011365155391881461));

                c.headingFeedback.set(Controller.proportional(5.417336692685077));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05571153496911709, 0.0037149553676846265));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10082509560962669, 0.0628386836163557));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015125111542723122, 0.0015935558408140481));

                c.maxAchievableForwardVelocity.set(75.27655433303899);
                c.maxAchievableStrafeVelocity.set(64.77483860421371);
                c.naturalForwardDeceleration.set(28.8883845217991);
                c.naturalStrafeDeceleration.set(65.55458533652964);
            }
    );

    // =========================================
    // CREATE FOLLOWER
    // =========================================

    public static Follower create(HardwareMap hardwareMap) {

        return new Follower(

                new PinpointLocalizer(
                        hardwareMap,
                        localizerConfig),

                new Mecanum(
                        hardwareMap,
                        drivetrainConfig),

                new Foresight(
                        foresightConfig)
        );
    }


    // =========================================
    // BACKWARD-COMPATIBLE FACTORY METHOD
    // =========================================

    public static Follower createFollower(HardwareMap hardwareMap) {

        return create(hardwareMap);
    }
}