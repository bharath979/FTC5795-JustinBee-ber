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

import org.firstinspires.ftc.teamcode.Subsystems.Constants;

import java.util.ArrayList;
import java.util.List;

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
    private static final double PUSH_POWER = 0.3;        // Pinpoint direction step
    private static final double PUSH_SECONDS = 0.7;
    private static final double SPIN_POWER = 0.4;        // Pinpoint offsets step: lower if wheels slip
    private static final double SPIN_SECONDS = 5.0;
    private static final double TEST_DISTANCE = 36.0;    // inches, Line and Curve tests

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
        double x = pushAndRead(drive, loc, new DrivePowers(PUSH_POWER, 0, 0), true);
        if (Double.isNaN(x)) { drive.stop(); return; }

        status("PINPOINT 2/3: strafe pod", "Robot drives LEFT a little...");
        loc = tuningLocalizer(false, false);
        zero(loc);
        double y = pushAndRead(drive, loc, new DrivePowers(0, PUSH_POWER, 0), false);
        if (Double.isNaN(y)) { drive.stop(); return; }

        if (Math.abs(x) < 1.0 || Math.abs(y) < 1.0) {
            drive.stop();
            showResult("PINPOINT: NOT ENOUGH MOVEMENT",
                    String.format("Forward read %.1f in, left read %.1f in.", x, y),
                    "Check pods touch the floor and are in X/Y ports. Run Motor Check first.");
            return;
        }
        boolean xRev = x < 0;
        boolean yRev = y < 0;

        // Step 3: offsets. Spin in place with 0 offsets: the reported position traces a
        // circle around the true center of rotation; its center gives the pod offsets.
        status("PINPOINT 3/3: offsets", "Robot SPINS in place for " + (int) SPIN_SECONDS + " s...");
        loc = tuningLocalizer(xRev, yRev);
        zero(loc);
        List<double[]> points = new ArrayList<>();
        double turned = 0, prev = loc.pose().heading();
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SPIN_SECONDS && !stopPressed()) {
            drive.drive(new DrivePowers(0, 0, SPIN_POWER), true);
            loc.update();
            Pose p = loc.pose();
            points.add(new double[]{p.x(), p.y()});
            turned += Angle.normalizeSigned(p.heading() - prev);
            prev = p.heading();
            telemetry.addLine("PINPOINT 3/3: spinning...");
            telemetry.addData("Turned (deg)", "%.0f", Math.toDegrees(turned));
            telemetry.update();
        }
        drive.stop();
        if (stopPressed()) return;

        if (Math.abs(turned) < 2 * Math.PI) {
            showResult("PINPOINT: DIDN'T SPIN A FULL TURN",
                    String.format("Only turned %.0f deg. Raise SPIN_POWER", Math.toDegrees(turned)),
                    "in PedroTuner.java and try again.");
            return;
        }
        double[] c = fitCircle(points);   // {centerX, centerY, radius, rmsError}
        if (c[2] > 24 || Double.isNaN(c[2])) {
            showResult("PINPOINT: BAD RESULT", "Offset came out over 24 in.",
                    "Check the pods and run it again.");
            return;
        }
        double xOffset = -c[1];
        double yOffset = -c[0];
        String xDir = xRev ? "REVERSED" : "FORWARD";
        String yDir = yRev ? "REVERSED" : "FORWARD";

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
            telemetry.addData("Spin quality", "%.2f in (under 0.5 is good)", c[3]);
            telemetry.addLine("Over 0.5: wheels slipped, lower SPIN_POWER and rerun.");
            telemetry.addLine("");
            telemetry.addLine("Press B to go back.");
            telemetry.update();
        }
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

    /** Drives briefly, coasts to a stop, returns X (forward) or Y (left) in inches. NaN if stopped. */
    private double pushAndRead(Mecanum drive, Localizer loc, DrivePowers powers, boolean readX) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < PUSH_SECONDS) {
            if (stopPressed()) return Double.NaN;
            drive.drive(powers, true);
            loc.update();
        }
        drive.stop();
        t.reset();
        while (opModeIsActive() && t.seconds() < 0.6) loc.update();
        return readX ? loc.pose().x() : loc.pose().y();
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

    /** Least-squares circle fit. Returns {centerX, centerY, radius, rms error}. */
    private static double[] fitCircle(List<double[]> pts) {
        int n = pts.size();
        double mx = 0, my = 0;
        for (double[] p : pts) { mx += p[0]; my += p[1]; }
        mx /= n;
        my /= n;
        double suu = 0, suv = 0, svv = 0, su = 0, sv = 0;
        for (double[] p : pts) {
            double u = p[0] - mx, v = p[1] - my, r = u * u + v * v;
            suu += u * u; suv += u * v; svv += v * v; su += u * r; sv += v * r;
        }
        double det = 2 * (suu * svv - suv * suv);
        double uc = (su * svv - sv * suv) / det;
        double vc = (sv * suu - su * suv) / det;
        double radius = Math.sqrt(uc * uc + vc * vc + (suu + svv) / n);
        double sum = 0;
        for (double[] p : pts) {
            double res = Math.hypot(p[0] - mx - uc, p[1] - my - vc) - radius;
            sum += res * res;
        }
        return new double[]{mx + uc, my + vc, radius, Math.sqrt(sum / n)};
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
