package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Subsystems.Constants;


/**
 * PEDRO TUNER: run it from the Driver Hub, no laptop needed.
 *
 * Menu (D-pad up/down to choose, A to run, B to stop a test and go back):
 *   1. Motor Check       - spins each wheel FORWARD one at a time. Any wheel spinning
 *                          backward: flip its direction in Constants.drivetrainConfig.
 *   2. Pinpoint Tuner    - drives forward, left, then spins in place by itself and shows
 *                          the pod directions + offsets to put in Constants.localizerConfig.
 *   3. Localization Test - drive with gamepad 1 and watch X / Y / heading.
 *   4. Line Test         - follows a straight line forward and back (uses Constants).
 *   5. Curve Test        - follows a curve out and back.
 *   6. Hold Test         - holds its position; push the robot and it should push back.
 *
 * The Foresight (speed / braking / gains) tuner is not here: it only runs from the
 * AutoTune webpage (http://192.168.43.1:10158 -> "3. Foresight Tuner").
 * Tests 4-6 use the Foresight values in Constants, so run them AFTER that.
 *
 * After changing Constants.java, rebuild and reinstall before running this again.
 */
@TeleOp(name = "Pedro Tuner", group = "Pedro")
public class PedroTuner extends LinearOpMode {

    // ---- Settings you can change ----
    private static final double MOTOR_CHECK_POWER = 0.3;
    private static final double MOTOR_CHECK_SECONDS = 2.0;
    // Pinpoint direction step: starts at PUSH_POWER and, only if the robot hasn't gone
    // PUSH_INCHES yet, builds up to PUSH_MAX_POWER. Gives up after PUSH_SECONDS.
    private static final double PUSH_POWER = 0.3;
    private static final double PUSH_MAX_POWER = 0.5;
    private static final double PUSH_INCHES = 6.0;
    private static final double PUSH_SECONDS = 1.5;
    private static final double SPIN_POWER = 0.3;        // Pinpoint offsets step: lower if wheels slip
    private static final int SPIN_COUNT = 4;             // alternates left, right, left, right
    private static final double SPIN_TURNS = 2.0;        // full turns measured in each spin
    private static final double SPIN_TIMEOUT = 12.0;     // seconds, per spin
    private static final double TEST_DISTANCE = 36.0;    // inches, Line and Curve tests

    private static final String TAG = "PedroTuner";   // results are also saved in the robot log

    private static final String[] MENU = {
            "1. Motor Check",
            "2. Pinpoint Tuner (odometry)",
            "3. Localization Test (drive + see pose)",
            "4. Line Test (needs Foresight tuned)",
            "5. Curve Test (needs Foresight tuned)",
            "6. Hold Test (needs Foresight tuned)",
    };

    private int selected = 0;
    private boolean lastUp, lastDown, lastA;

    @Override
    public void runOpMode() {
        telemetry.addLine("PEDRO TUNER");
        telemetry.addLine("Press START, then pick a tuner with the D-pad and A.");
        telemetry.addLine("Clear ~4 ft around the robot. B stops any test.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, a = gamepad1.a;
            if (up && !lastUp) selected = (selected + MENU.length - 1) % MENU.length;
            if (down && !lastDown) selected = (selected + 1) % MENU.length;
            lastUp = up;
            lastDown = down;

            if (a && !lastA) {
                switch (selected) {
                    case 0: motorCheck(); break;
                    case 1: pinpointTuner(); break;
                    case 2: localizationTest(); break;
                    case 3: lineTest(); break;
                    case 4: curveTest(); break;
                    case 5: holdTest(); break;
                }
                waitForRelease();
            }
            lastA = a;

            telemetry.addLine("PEDRO TUNER  (D-pad = choose, A = run)");
            telemetry.addLine("");
            for (int i = 0; i < MENU.length; i++) {
                telemetry.addLine((i == selected ? ">> " : "   ") + MENU[i]);
            }
            telemetry.addLine("");
            telemetry.addLine("Foresight tuning: use the AutoTune webpage");
            telemetry.addLine("http://192.168.43.1:10158");
            telemetry.update();
        }
    }

    // =====================================================================
    // 1. MOTOR CHECK
    // =====================================================================
    private void motorCheck() {
        String[] labels = {"FRONT LEFT", "FRONT RIGHT", "BACK LEFT", "BACK RIGHT"};
        String[] names = {
                Constants.drivetrainConfig.frontLeftName.get(),
                Constants.drivetrainConfig.frontRightName.get(),
                Constants.drivetrainConfig.backLeftName.get(),
                Constants.drivetrainConfig.backRightName.get(),
        };
        DcMotorSimple.Direction[] dirs = {
                Constants.drivetrainConfig.frontLeftDirection.get(),
                Constants.drivetrainConfig.frontRightDirection.get(),
                Constants.drivetrainConfig.backLeftDirection.get(),
                Constants.drivetrainConfig.backRightDirection.get(),
        };

        for (int i = 0; i < 4 && opModeIsActive(); i++) {
            DcMotor motor = hardwareMap.dcMotor.get(names[i]);
            motor.setDirection(dirs[i]);
            ElapsedTime t = new ElapsedTime();
            motor.setPower(MOTOR_CHECK_POWER);
            while (opModeIsActive() && t.seconds() < MOTOR_CHECK_SECONDS && !stopPressed()) {
                telemetry.addLine("MOTOR CHECK  " + (i + 1) + " / 4");
                telemetry.addLine("Spinning: " + labels[i] + "  (\"" + names[i] + "\")");
                telemetry.addLine("");
                telemetry.addLine("It should roll the robot FORWARD.");
                telemetry.addLine("Wrong wheel?  -> fix the name in drivetrainConfig");
                telemetry.addLine("Backward?     -> flip FORWARD/REVERSE for it");
                telemetry.update();
            }
            motor.setPower(0);
            if (stopPressed()) return;
            sleep(400);
        }
        showResult("MOTOR CHECK DONE",
                "If every wheel spun forward, the drivetrain is good.",
                "Otherwise edit Subsystems/Constants.java -> drivetrainConfig.");
    }

    // =====================================================================
    // 2. PINPOINT TUNER
    // =====================================================================
    private void pinpointTuner() {
        Mecanum drive = new Mecanum(hardwareMap, Constants.drivetrainConfig);

        // Step 1: pod directions (offsets don't matter for straight moves)
        status("PINPOINT 1/3: forward pod", "Robot drives FORWARD a little...");
        Localizer loc = tuningLocalizer(false, false);
        zero(loc);
        Push forward = push(drive, loc, true);
        if (forward == null) return;
        if (!pushOk("FORWARD", "X", forward.x, forward.y, forward)) return;

        status("PINPOINT 2/3: strafe pod", "Robot drives LEFT a little...");
        loc = tuningLocalizer(false, false);
        zero(loc);
        Push left = push(drive, loc, false);
        if (left == null) return;
        if (!pushOk("LEFT", "Y", left.y, left.x, left)) return;

        double x = forward.x, y = left.y;
        boolean xRev = x < 0;
        boolean yRev = y < 0;

        // Step 3: offsets. With 0 offsets set, a pod that isn't at the center rolls while the
        // robot spins in place. Distance rolled / angle turned = how far off center it is.
        // Spinning both ways and averaging cancels out most of the robot's wandering.
        loc = tuningLocalizer(xRev, yRev);
        zero(loc);
        double[][] spins = new double[SPIN_COUNT][];
        double xOffset = 0, yOffset = 0;
        for (int i = 0; i < SPIN_COUNT; i++) {
            spins[i] = spin(drive, loc, i);
            if (spins[i] == null) return;
            xOffset += spins[i][0] / SPIN_COUNT;
            yOffset += spins[i][1] / SPIN_COUNT;
        }
        double spread = 0;   // how far the worst spin is from the average
        for (double[] one : spins) {
            spread = Math.max(spread, Math.hypot(one[0] - xOffset, one[1] - yOffset));
        }
        if (Math.hypot(xOffset, yOffset) > 24) {
            showResult("PINPOINT: BAD RESULT", "Offset came out over 24 in.",
                    "Check the pods and run it again.");
            return;
        }
        String xDir = xRev ? "REVERSED" : "FORWARD";
        String yDir = yRev ? "REVERSED" : "FORWARD";
        RobotLog.ii(TAG, "RESULT xPodOffset=%.3f yPodOffset=%.3f in xDir=%s yDir=%s spread=%.2f in",
                xOffset, yOffset, xDir, yDir, spread);

        while (opModeIsActive() && !stopPressed()) {
            telemetry.addLine("PINPOINT TUNER DONE");
            telemetry.addLine("Put these in Subsystems/Constants.java,");
            telemetry.addLine("inside localizerConfig:");
            telemetry.addLine("");
            telemetry.addLine(String.format("c.xPodOffset.set(%.3f);", xOffset));
            telemetry.addLine(String.format("c.yPodOffset.set(%.3f);", yOffset));
            telemetry.addLine("c.xPodDirection.set(GoBildaPinpointDriver");
            telemetry.addLine("        .EncoderDirection." + xDir + ");");
            telemetry.addLine("c.yPodDirection.set(GoBildaPinpointDriver");
            telemetry.addLine("        .EncoderDirection." + yDir + ");");
            telemetry.addLine("");
            telemetry.addData("Was", "x %.3f, y %.3f",
                    Constants.localizerConfig.xPodOffset.get(), Constants.localizerConfig.yPodOffset.get());
            telemetry.addData("Spread between spins", "%.2f in (under 0.5 is good)", spread);
            telemetry.addLine("Over 0.5: check pods press on the floor, then rerun.");
            telemetry.addLine("");
            telemetry.addLine("Press B to go back.");
            telemetry.update();
        }
    }

    /** One spin in place. Returns {xPodOffset, yPodOffset} in inches, or null if it was stopped or failed. */
    private double[] spin(Mecanum drive, Localizer loc, int index) {
        double power = index % 2 == 0 ? SPIN_POWER : -SPIN_POWER;
        double turned = 0, forward = 0, left = 0;
        boolean measuring = false;   // the first half turn is skipped while the robot gets up to speed
        Pose prev = loc.pose();
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SPIN_TIMEOUT
                && Math.abs(turned) < SPIN_TURNS * 2 * Math.PI) {
            if (stopPressed()) {
                drive.stop();
                return null;
            }
            drive.drive(new DrivePowers(0, 0, power), true);
            loc.update();
            Pose now = loc.pose();
            double dh = Angle.normalizeSigned(now.heading() - prev.heading());
            turned += dh;
            if (measuring) {
                double[] move = robotMove(now.x() - prev.x(), now.y() - prev.y(), prev.heading() + dh / 2);
                forward += move[0];
                left += move[1];
            } else if (Math.abs(turned) > Math.PI) {
                measuring = true;
                turned = 0;
            }
            prev = now;
            telemetry.addLine("PINPOINT 3/3: spin " + (index + 1) + " of " + SPIN_COUNT);
            telemetry.addData("Turned (deg)", "%.0f", Math.toDegrees(turned));
            telemetry.addLine("Hold B to stop.");
            telemetry.update();
        }
        drive.stop();
        if (!opModeIsActive()) return null;
        if (!measuring || Math.abs(turned) < SPIN_TURNS * 2 * Math.PI) {
            showResult("PINPOINT: DIDN'T SPIN FAR ENOUGH",
                    String.format("Spin %d ran out of time. Raise SPIN_POWER", index + 1),
                    "in PedroTuner.java and try again.");
            return null;
        }
        double[] offsets = podOffsets(forward, left, turned);
        RobotLog.ii(TAG, "spin %d: xPodOffset=%.3f yPodOffset=%.3f in %.1f s",
                index + 1, offsets[0], offsets[1], t.seconds());

        // Let the robot stop completely before it spins the other way
        t.reset();
        while (opModeIsActive() && t.seconds() < 0.7) loc.update();
        return offsets;
    }

    /** Turns a field movement into {forward, left} as seen by a robot facing the given heading. */
    private static double[] robotMove(double dx, double dy, double heading) {
        return new double[]{
                dx * Math.cos(heading) + dy * Math.sin(heading),
                -dx * Math.sin(heading) + dy * Math.cos(heading)};
    }

    /** Turning left, a pod on the LEFT rolls backward and a pod in FRONT rolls left. */
    private static double[] podOffsets(double forward, double left, double turned) {
        return new double[]{-forward / turned, left / turned};
    }

    /** A Pinpoint localizer with 0 offsets and the given directions, for measuring. */
    private Localizer tuningLocalizer(boolean xReversed, boolean yReversed) {
        PinpointConfig config = new PinpointConfig(c -> {
            c.name.set(Constants.localizerConfig.name.get());
            c.podType.set(Constants.localizerConfig.podType.get());
            c.xPodOffset.set(0.0);
            c.yPodOffset.set(0.0);
            c.xPodDirection.set(xReversed ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                    : GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.yPodDirection.set(yReversed ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                    : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        });
        return new PinpointLocalizer(hardwareMap, config);
    }

    /** What the Pinpoint saw during one short drive. */
    private static class Push {
        double x, y, headingDeg;        // inches, inches, degrees
        int xTicks, yTicks;             // raw pod counts, before any settings are applied
        GoBildaPinpointDriver.DeviceStatus status;
    }

    /** Drives forward (or left) about PUSH_INCHES and coasts to a stop. Null if B was pressed. */
    private Push push(Mecanum drive, Localizer loc, boolean forward) {
        // Same device the localizer uses, so this reads the values loc.update() just fetched
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class,
                Constants.localizerConfig.name.get());
        Pose start = loc.pose();
        int startX = pinpoint.getEncoderX(), startY = pinpoint.getEncoderY();

        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < PUSH_SECONDS
                && Math.hypot(loc.pose().x() - start.x(), loc.pose().y() - start.y()) < PUSH_INCHES) {
            if (stopPressed()) {
                drive.stop();
                return null;
            }
            double power = PUSH_POWER + (PUSH_MAX_POWER - PUSH_POWER) * t.seconds() / PUSH_SECONDS;
            drive.drive(forward ? new DrivePowers(power, 0, 0) : new DrivePowers(0, power, 0), true);
            loc.update();
        }
        drive.stop();
        t.reset();
        while (opModeIsActive() && t.seconds() < 0.6) loc.update();
        if (!opModeIsActive()) return null;

        Push p = new Push();
        p.x = loc.pose().x() - start.x();
        p.y = loc.pose().y() - start.y();
        p.headingDeg = Math.toDegrees(Angle.normalizeSigned(loc.pose().heading() - start.heading()));
        p.xTicks = pinpoint.getEncoderX() - startX;
        p.yTicks = pinpoint.getEncoderY() - startY;
        p.status = pinpoint.getDeviceStatus();
        RobotLog.ii(TAG, "push %s: x=%.2f in y=%.2f in heading=%.1f deg xTicks=%d yTicks=%d status=%s",
                forward ? "FORWARD" : "LEFT", p.x, p.y, p.headingDeg, p.xTicks, p.yTicks, p.status);
        return p;
    }

    /**
     * True if the pod that should have moved did. Otherwise shows what went wrong.
     * @param wanted distance on the axis that should have moved; other = the other axis
     */
    private boolean pushOk(String direction, String pod, double wanted, double other, Push p) {
        String advice;
        if (Math.abs(wanted) >= 1.0 && Math.abs(wanted) > Math.abs(other)) {
            return true;
        } else if (Math.abs(other) >= 1.0) {
            advice = "The OTHER pod moved more. If the robot really went " + direction
                    + ", swap the X/Y pod cables. If it went another way, run Motor Check.";
        } else {
            advice = "If the robot DID move: the " + pod + " pod isn't rolling on the floor."
                    + " If it DIDN'T: run Motor Check, charge the battery, or raise PUSH_MAX_POWER.";
        }
        RobotLog.ii(TAG, "push %s failed: %s", direction, advice);
        while (opModeIsActive() && !stopPressed()) {
            telemetry.addLine("PINPOINT: PROBLEM DRIVING " + direction);
            telemetry.addData("X / Y moved (in)", "%.1f / %.1f", p.x, p.y);
            telemetry.addData("X / Y pod ticks", "%d / %d", p.xTicks, p.yTicks);
            telemetry.addData("Turned (deg)", "%.0f", p.headingDeg);
            telemetry.addData("Pinpoint status", p.status);
            telemetry.addLine("");
            telemetry.addLine(advice);
            telemetry.addLine("");
            telemetry.addLine("Press B to go back.");
            telemetry.update();
        }
        return false;
    }

    /** Sets the pose to 0 and waits (max 0.5 s) until the Pinpoint reports it. Robot must be still. */
    private void zero(Localizer loc) {
        sleep(300);
        loc.setPose(Pose.zero());
        ElapsedTime t = new ElapsedTime();
        do {
            loc.update();
        } while (opModeIsActive() && t.seconds() < 0.5
                && (Math.abs(loc.pose().x()) > 0.5 || Math.abs(loc.pose().y()) > 0.5
                || Math.abs(loc.pose().heading()) > 0.05));
    }

    // =====================================================================
    // 3. LOCALIZATION TEST
    // =====================================================================
    private void localizationTest() {
        Mecanum drive = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        Localizer loc = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        zero(loc);
        while (opModeIsActive() && !stopPressed()) {
            drive.drive(new DrivePowers(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x), true);
            loc.update();
            Pose p = loc.pose();
            telemetry.addLine("LOCALIZATION TEST  (B = back)");
            telemetry.addLine("Left stick = drive, right stick = turn");
            telemetry.addData("X (in, forward +)", "%.2f", p.x());
            telemetry.addData("Y (in, left +)", "%.2f", p.y());
            telemetry.addData("Heading (deg, CCW +)", "%.1f", Math.toDegrees(p.heading()));
            telemetry.addLine("");
            telemetry.addLine("Checks: drive forward -> X goes up");
            telemetry.addLine("        strafe left   -> Y goes up");
            telemetry.addLine("        turn left     -> heading goes up");
            telemetry.addLine("        spin in place -> X/Y barely change");
            telemetry.update();
        }
        drive.stop();
    }

    // =====================================================================
    // 4-6. FOLLOWER TESTS (need Foresight tuned)
    // =====================================================================
    private void lineTest() {
        Path out = line(Pose.zero(), new Pose(TEST_DISTANCE, 0, 0)).constant(0);
        Path back = line(new Pose(TEST_DISTANCE, 0, 0), Pose.zero()).constant(0);
        runBackAndForth("LINE TEST", out, back);
    }

    private void curveTest() {
        Path out = curve(Pose.zero(), new Pose(TEST_DISTANCE, 0), new Pose(TEST_DISTANCE, TEST_DISTANCE)).tangent();
        Path back = curve(new Pose(TEST_DISTANCE, TEST_DISTANCE), new Pose(TEST_DISTANCE, 0), Pose.zero()).tangent();
        runBackAndForth("CURVE TEST", out, back);
    }

    private void runBackAndForth(String title, Path out, Path back) {
        Follower follower = Constants.create(hardwareMap);
        sleep(300);
        follower.setPose(Pose.zero());
        follower.update();
        follower.follow(out);
        boolean goingOut = true;
        while (opModeIsActive() && !stopPressed()) {
            follower.update();
            if (follower.atParametricEnd()) {
                follower.follow(goingOut ? back : out);
                goingOut = !goingOut;
            }
            showFollower(title, follower, goingOut ? "going out" : "coming back");
        }
        follower.stop();
    }

    private void holdTest() {
        Follower follower = Constants.create(hardwareMap);
        sleep(300);
        follower.setPose(Pose.zero());
        follower.update();
        follower.hold(Pose.zero());
        while (opModeIsActive() && !stopPressed()) {
            follower.update();
            showFollower("HOLD TEST", follower, "push the robot: it should return to 0,0");
        }
        follower.stop();
    }

    private void showFollower(String title, Follower follower, String note) {
        Pose p = follower.pose();
        telemetry.addLine(title + "  (B = stop)");
        telemetry.addLine(note);
        telemetry.addData("Mode", follower.mode());
        telemetry.addData("X (in)", "%.2f", p.x());
        telemetry.addData("Y (in)", "%.2f", p.y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(p.heading()));
        telemetry.addLine("");
        telemetry.addLine("Overshoots / wobbles: run the Foresight Tuner");
        telemetry.addLine("on the AutoTune webpage.");
        telemetry.update();
    }

    // =====================================================================
    // Helpers
    // =====================================================================
    /** True while B is held. The menu waits for B to be released before going on. */
    private boolean stopPressed() {
        return gamepad1.b;
    }

    private void status(String title, String detail) {
        telemetry.addLine(title);
        telemetry.addLine(detail);
        telemetry.addLine("Press B to stop");
        telemetry.update();
    }

    private void showResult(String title, String line1, String line2) {
        while (opModeIsActive() && !stopPressed()) {
            telemetry.addLine(title);
            telemetry.addLine(line1);
            telemetry.addLine(line2);
            telemetry.addLine("");
            telemetry.addLine("Press B to go back.");
            telemetry.update();
        }
    }

    private void waitForRelease() {
        while (opModeIsActive() && (gamepad1.a || gamepad1.b)) idle();
        lastA = false;
    }
}
