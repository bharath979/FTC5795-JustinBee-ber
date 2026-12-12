package org.firstinspires.ftc.teamcode.Subsystems;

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

/**
 * All Pedro Pathing settings for this robot, in one place.
 *
 * There are three configs:
 *   1. drivetrainConfig - motor names + directions     (AutoTune: "Mecanum Tuner")
 *   2. localizerConfig  - Pinpoint name, pods, offsets (AutoTune: "Pinpoint Tuner")
 *   3. foresightConfig  - path-following gains          (AutoTune: "Foresight Tuner")
 *
 * After each AutoTune procedure finishes, open its "Java" tab, copy the generated
 * config and paste it over the matching one below. See PEDRO_NOTES.md in the project folder.
 *
 * Use it in any OpMode with:   Follower follower = Constants.create(hardwareMap);
 */
public class Constants {

    // 1. DRIVETRAIN
    // Copied from Subsystems/Drivetrain.java (same names and directions your TeleOp uses).
    // The Mecanum Tuner can confirm these.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeftMotor");
        c.backLeftName.set("backLeftMotor");
        c.frontRightName.set("frontRightMotor");
        c.backRightName.set("backRightMotor");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

        // Motors brake (instead of coasting) when the sticks are released in TeleOp
        c.manualBrakeMode.set(true);
    });

    // 2. LOCALIZER (goBILDA Pinpoint)
    // "odo" is the name your Odometry subsystem already uses in the robot config.
    // The offsets are the ones in Subsystems/Odometry.java (-84 mm, -168 mm) converted to
    // inches, but that file says they were never measured. Run the Pinpoint Tuner and
    // paste its result here.
    //   xPodOffset: how far LEFT of the robot's center the forward (X) pod is (right = negative)
    //   yPodOffset: how far FORWARD of the center the strafe (Y) pod is (back = negative)
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odo");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-3.307);   // -84 mm
        c.yPodOffset.set(-6.614);   // -168 mm
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
    });

    // 3. FORESIGHT (path-following algorithm)
    // !!! PLACEHOLDER VALUES from the Pedro docs' example robot, NOT this robot. !!!
    // Run the Foresight Tuner and replace this whole block with its Java output before you
    // follow any paths. Until then paths may overshoot or drive too fast.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.3);
        Controller secondaryTranslationalForward = Controller.proportional(0.1);
        Controller primaryTranslationalLateral = Controller.proportional(0.3);
        Controller secondaryTranslationalLateral = Controller.proportional(0.1);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.010978350889324107));
        c.brake.set(Controller.proportionalFeedforward(0.008731598255925491));

        c.headingFeedback.set(Controller.proportional(5.258721785960744));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05642143125655298, 0.0063829525363003695));

        c.linearBrakeCoefficients.set(Matrix.diag(0.10605894992901523, 0.08719146175596092));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014663966976606565, 0.0013837064502458813));

        c.maxAchievableForwardVelocity.set(72.72923108818539);
        c.maxAchievableStrafeVelocity.set(52.34323936525474);
        c.naturalForwardDeceleration.set(85.01144677379789);
        c.naturalStrafeDeceleration.set(104.49787535782846);
    });

    /** Builds the Follower (drivetrain + Pinpoint + Foresight). Call once in init(). */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
