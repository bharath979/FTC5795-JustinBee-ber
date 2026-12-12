package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.Subsystems.Constants;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Example autonomous using Pedro Pathing. Copy this to start a real auto.
 *
 * Pedro coordinates (inches / degrees here):
 *   +x = robot's forward at start, +y = robot's left, heading counterclockwise-positive.
 *
 * What it does: drives 24 in forward, curves to (36, 24) turning to face 90 degrees,
 * waits 1 s ("score" here), then drives back to the start.
 *
 * ONLY run this after the Foresight Tuner: the Foresight numbers in Constants.java
 * are placeholders until then.
 */
@Autonomous(name = "Pedro Example Auto", group = "Pedro")
public class PedroExampleAuto extends OpMode {

    private Follower follower;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private int state = 0;

    // PoseFactory.degrees() lets you write headings in degrees.
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose   = p.of(0, 0, 0);
    private final Pose forwardPose = p.of(24, 0, 0);
    private final Pose controlPose = p.of(36, 0, 0);    // pulls the curve; robot doesn't stop here
    private final Pose scorePose   = p.of(36, 24, 90);

    private Path startToForward;
    private Path forwardToScore;
    private Path scoreToStart;

    private void buildPaths() {
        // .linear(a, b) turns smoothly from a's heading to b's heading along the path.
        // Leave it off and the robot faces the way it drives (tangential).
        startToForward = line(startPose, forwardPose).linear(startPose, forwardPose);
        forwardToScore = curve(forwardPose, controlPose, scorePose).linear(forwardPose, scorePose);
        scoreToStart   = line(scorePose, startPose).linear(scorePose, startPose);
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);   // must match where the robot actually sits
        buildPaths();
    }

    @Override
    public void start() {
        follower.follow(startToForward);
        state = 0;
    }

    @Override
    public void loop() {
        follower.update();   // REQUIRED every loop: reads odometry and drives the motors

        // Simple state machine. follower.following() goes false when a path is done
        // (the robot then holds its end position until the next command).
        switch (state) {
            case 0:
                if (!follower.following()) {
                    follower.follow(forwardToScore);
                    state = 1;
                }
                break;
            case 1:
                if (!follower.following()) {
                    // Put scoring code here (shooter, intake, etc.)
                    stateTimer.reset();
                    state = 2;
                }
                break;
            case 2:
                if (stateTimer.seconds() > 1.0) {
                    follower.follow(scoreToStart);
                    state = 3;
                }
                break;
            case 3:
                if (!follower.following()) {
                    state = 4;   // done, the follower keeps holding the final pose
                }
                break;
        }

        Pose pose = follower.pose();   // inches and RADIANS
        telemetry.addData("State", state);
        telemetry.addData("Mode", follower.mode());
        telemetry.addData("X (in)", pose.x());
        telemetry.addData("Y (in)", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) follower.stop();
    }
}
