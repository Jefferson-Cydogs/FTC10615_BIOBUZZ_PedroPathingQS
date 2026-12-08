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
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;


public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("FrontLeftWheel");
                c.frontRightName.set("FrontRightWheel");
                c.backLeftName.set("BackLeftWheel");
                c.backRightName.set("BackRightWheel");

                c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

                c.manualBrakeMode.set(true);
            }
    );

    public static PinpointConfig localizerConfig = new PinpointConfig(
            c -> {
                c.name.set("Pinpoint");
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
                c.xPodOffset.set(6.96850394);
                c.yPodOffset.set(0.03937008);
                c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
                c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
                c.globalDistanceUnit.set(DistanceUnit.INCH);
                c.offsetUnits.set(DistanceUnit.INCH);
            }
    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                /*
                // End Constraints, with default values. Only enable if follower is taking too long to finish paths.
                c.parametricTConstraint.set(0.025);
                c.velocityConstraint.set(0.1);
                c.translationalConstraint.set(0.1);
                c.headingConstraint.set(0.007);
                c.timeoutConstraint.set(100.0);
                // Path Constraints, with default values. Adding default values is harmless, but adding finite acceleration/velocity/deceleration constraints is an actual behavior change.
                c.brakeAggression.set(1.0);
                c.maxBrakingPower.set(0.2);
                c.maxAccelerationConstraint.set(ForesightConfig.Constraint.NONE);
                c.maxVelocityConstraint.set(ForesightConfig.Constraint.NONE);
                c.maxDecelerationConstraint.set(ForesightConfig.Constraint.NONE);
                c.maxDecelerationScale.set(ForesightConfig.Constraint.NONE);
                c.coastDownToVelocity.set(0.0);
                // Foresight Constraints, with default values.
                c.headingDriveRatio.set(0.5);
                c.brakeAtEnd.set(true);
                c.translationalDeviationTolerance.set(2.5);
                c.headingDeviationTolerance.set(Math.toRadians(11.25));
                c.cosineScale.set(false);
                */
                Controller primaryTranslationalForward = Controller.proportional(0.4360858482380966);
                Controller secondaryTranslationalForward = Controller.proportional(0.16112206849550592);
                Controller primaryTranslationalLateral = Controller.proportional(0.6254938755450945);
                Controller secondaryTranslationalLateral = Controller.proportional(0.23110327350974083);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01487443553846202));
                c.brake.set(Controller.proportionalFeedforward(0.012643270207692717));

                c.headingFeedback.set(Controller.proportional(6.092207875596063));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0663225274549508, 0.003989985557767507));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0955602311743962, 0.06980903680769505));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002031149513867104, 0.0019547166161674144));

                c.maxAchievableForwardVelocity.set(65.89418619052196);
                c.maxAchievableStrafeVelocity.set(53.83390374968153);
                c.naturalForwardDeceleration.set(31.699614997206584);
                c.naturalStrafeDeceleration.set(74.97660007856315);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
