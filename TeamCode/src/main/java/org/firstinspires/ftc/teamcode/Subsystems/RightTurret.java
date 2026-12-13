package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The turret driven by ONLY the right servo. The left servo is never commanded,
 * so it gets no signal and should just be carried along.
 *
 * Aims exactly like {@link Turret}: same camera tracking, speed, direction and
 * travel limits, so tune those in Turret.java and both classes follow.
 *
 * Don't create this and a normal Turret in the same OpMode: both would command
 * the right servo.
 */
public class RightTurret extends Turret {

    public RightTurret(HardwareMap hardwareMap, String rightServoName) {
        super(hardwareMap, rightServoName);
    }
}
