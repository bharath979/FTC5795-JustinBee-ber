package org.firstinspires.ftc.teamcode.Subsystems;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.Subsystems.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.Subsystems.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.Subsystems.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.Subsystems.procedures.Tests;

/**
 * Tuning procedures for Pedro Pathing's AutoTune webpage.
 *
 * These are NOT OpModes, so they will not show up on the Driver Hub list.
 * Instead, with the code installed on the robot:
 *   1. Connect your laptop to the robot's Wi-Fi (same network as the Driver Hub).
 *   2. Open  http://192.168.43.1:10158  in a browser.
 *   3. Pick a procedure below and follow the on-screen steps.
 *   4. When it finishes, open the "Java" tab and paste the result into Constants.java.
 *
 * Tune in this order: Mecanum -> Pinpoint -> Foresight -> Tests.
 * Every time you change Constants.java, rebuild and reinstall before the next step.
 */
public class Tuning {

    /** Step 1: checks motor names and spin directions. */
    @Tuner(name = "1. Mecanum Tuner")
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    /**
     * Step 2: finds Pinpoint pod directions and offsets. Passing the drivetrain lets it
     * spin the robot by itself to measure the offsets (you can also pick "manual" in the
     * webpage and turn the robot 180 degrees by hand).
     */
    @Tuner(name = "2. Pinpoint Tuner")
    public static Procedure pinpointTuner() {
        return new PinpointTuner(hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

    /**
     * Step 3: drives the robot to measure top speed, braking and gains for Foresight.
     * Needs about 4 feet of clear space in front of and to the LEFT of the robot.
     */
    @Tuner(name = "3. Foresight Tuner")
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig)
        );
    }

    /**
     * Step 4: checks everything together (Line, Curve, Hold, Localization,
     * Odometry, Driving and Pose tests).
     */
    @Tuner(name = "4. Tests")
    public static Procedure tests() {
        return new Tests(
                hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig),
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                () -> new Foresight(Constants.foresightConfig)
        );
    }
}
