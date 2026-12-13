package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.BlueCamera;
import org.firstinspires.ftc.teamcode.Subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.Subsystems.RedCamera;
import org.firstinspires.ftc.teamcode.Subsystems.RightTurret;

/**
 * Turns the turret with the right servo only, following the goal AprilTags the
 * Limelight sees. With no tag it holds still, then goes back to center.
 *
 * BACK switches between blue and red tags (during INIT or while running).
 * Drives like MainTeleOp: left stick moves, right stick turns.
 */
@TeleOp(name = "Right Turret Camera", group = "Test")
public class RightTurretTeleOp extends LinearOpMode {

    // Stick readings smaller than this count as 0 (same as MainTeleOp).
    private static final double STICK_DEADZONE = 0.08;

    @Override
    public void runOpMode() {
        BlueCamera blueCamera = new BlueCamera();
        blueCamera.initiate(hardwareMap);
        RedCamera redCamera = new RedCamera();
        redCamera.initiate(hardwareMap);
        Drivetrain drivetrain = new Drivetrain();
        drivetrain.initiate(hardwareMap);

        RightTurret turret = new RightTurret(hardwareMap, "TurretRight");

        boolean redAlliance = false;
        while (opModeInInit()) {
            if (gamepad1.backWasPressed()) {
                redAlliance = !redAlliance;
            }
            telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
            telemetry.addLine("Press BACK to switch");
            telemetry.addLine("The turret snaps to center when you press Play.");
            telemetry.update();
        }

        waitForStart();

        if (opModeIsActive()) {
            turret.center();
        }

        while (opModeIsActive()) {
            double y = -deadzone(gamepad1.left_stick_y);
            double x = deadzone(gamepad1.left_stick_x) * 1.1;
            double rx = deadzone(gamepad1.right_stick_x);
            drivetrain.run(x, y, rx);

            if (gamepad1.backWasPressed()) {
                redAlliance = !redAlliance;
            }
            

            Double aimTx = redAlliance ? redCamera.getAimTx() : blueCamera.getAimTx();
            double frameTimestamp = redAlliance ? redCamera.getFrameTimestamp() : blueCamera.getFrameTimestamp();
            turret.track(aimTx, frameTimestamp);

            telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
            // Should shrink toward 0 as the turret turns
            telemetry.addData("Aim Error tx (deg)", aimTx == null ? "no tag" : String.format("%.1f", aimTx));
            telemetry.addData("Right Servo", "%.3f", turret.getRightServoPosition());
            telemetry.addData("Turret Angle (deg, right +)", "%.1f", turret.getAngleDegrees());
            telemetry.addData("At Limit", turret.isAtLimit());
            telemetry.update();
        }

        drivetrain.stop();
        // Both cameras share the same Limelight, so closing one stops it.
        blueCamera.close();
    }

    /** Returns 0 for small stick readings, so stick drift doesn't move the robot. */
    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }
}
