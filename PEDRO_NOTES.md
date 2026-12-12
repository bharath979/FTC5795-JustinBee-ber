# Pedro Pathing: setup notes (Team 5795)

Pedro Pathing **3.0.2** (the newest release, with the "Foresight" algorithm) plus
**AutoTune 1.0.3**, the tuning webpage the robot hosts itself. Docs: https://pedropathing.com

---

## What changed

### Gradle (build files)
| File | Change |
|---|---|
| `build.dependencies.gradle` | Added the Pedro maven repo (`https://repo.dairy.foundation/releases/`) and two dependencies: `com.pedropathing:revhub:3.0.2` and `com.pedropathing:tuning:1.0.3` |
| `build.common.gradle` | `compileSdkVersion 30` → `compileSdk 34` (what the official Pedro quickstart uses) |
| `FtcRobotController/build.gradle` | Same `compileSdk 34` change |

After pulling these changes, Android Studio shows a **"Sync Now"** banner. Click it. Android SDK 34 is
already installed on this laptop. If another laptop is missing it, open Android Studio's SDK Manager and
install "Android 14 (API 34)".

### Where everything is
All paths are under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`
(in Android Studio: **TeamCode → java → org.firstinspires.ftc.teamcode**).

```
teamcode/
├── PedroExampleAuto.java        NEW  example Pedro autonomous (next to Auto, RedAuto, ...)
├── PedroTuner.java              NEW  Driver Hub tuner (no laptop needed)
├── OdometryAutoTuner.java       changed (Pinpoint driver switch)
├── OdometryTest.java            changed (comment only)
└── Subsystems/
    ├── Constants.java           NEW  all Pedro settings + Constants.create(hardwareMap)
    ├── Tuning.java              NEW  the tuning class (4 AutoTune procedures)
    ├── Odometry.java            changed (Pinpoint driver switch)
    └── procedures/              NEW  the official tuner code Tuning.java uses
        ├── MecanumTuner.java
        ├── PinpointTuner.java
        ├── AutoOffsets.java
        ├── ForesightTuner.java
        └── Tests.java
```

| File | What it is |
|---|---|
| `Subsystems/Constants.java` | **All Pedro settings.** Drivetrain motor names and directions, Pinpoint settings, Foresight gains. `Constants.create(hardwareMap)` builds the `Follower`. Import it with `import org.firstinspires.ftc.teamcode.Subsystems.Constants;` |
| `Subsystems/Tuning.java` | **The tuning class.** Registers the 4 tuning procedures with AutoTune. |
| `Subsystems/procedures/*.java` | The official tuner procedures, copied from Pedro's quickstart: Mecanum, Pinpoint, AutoOffsets, Foresight and Tests. The only edit: the Pinpoint tuner's default name is `odo` instead of `pinpoint`. You shouldn't need to touch these. |
| `PedroExampleAuto.java` | Example autonomous: a line, a curve, a 1 s wait, then back to start. Copy it to write real autos. |

### Pinpoint driver switch
- `Subsystems/PinPointDriver.java` was **deleted**. It was a copy of goBILDA's driver that registered the
  same config tag (`goBILDAPinpoint`) as the Pinpoint driver already built into the FTC SDK, so the two
  conflicted over the "odo" device. You can get it back from git history if ever needed.
- `Subsystems/Odometry.java` and `OdometryAutoTuner.java` now use the SDK's
  `com.qualcomm.hardware.gobilda.GoBildaPinpointDriver`. It has the same methods, so nothing else changed,
  and Pedro uses the same driver.
- On the Driver Hub, make sure "odo" is set to type **goBILDA Pinpoint Odometry Computer** (re-select
  it in the robot configuration if it shows an error).

### Not changed
`MainTeleOp`, `Auto`, `RedAuto`, `SimpleAuto`, `Drivetrain` and the other subsystems are untouched.
Pedro runs alongside them.

### Pre-filled values in `Constants.java`
- **Drivetrain:** `frontLeftMotor`, `backLeftMotor`, `frontRightMotor`, `backRightMotor`, with the left
  side REVERSE and the right side FORWARD. Copied from `Subsystems/Drivetrain.java`.
- **Pinpoint:** name `odo`, goBILDA 4-bar pods, offsets -3.307 in / -6.614 in (the -84 mm / -168 mm from
  `Odometry.java`, which that file says were **never measured**).
- **Foresight:** ⚠️ **placeholder numbers from Pedro's docs example robot.** Replace them by running the
  Foresight Tuner before you follow real paths.

---

## Quick tuning from the Driver Hub: "Pedro Tuner"

`PedroTuner.java` is a TeleOp called **Pedro Tuner** (group "Pedro"). Pick it on the Driver Hub,
press INIT and then START, choose with the **D-pad**, run with **A**, and stop or go back with **B**.

| Menu item | What it does | What you change |
|---|---|---|
| 1. Motor Check | Spins each wheel forward, one at a time, for 2 s | Any wheel going backward: flip its direction in `drivetrainConfig` |
| 2. Pinpoint Tuner | Drives forward, then left, then **spins in place for 5 s by itself** | Copy the 4 lines it shows into `localizerConfig` |
| 3. Localization Test | Drive with gamepad 1 and watch X / Y / heading | Nothing. It's a check. |
| 4. Line Test | Follows 36 in forward and back, over and over | Needs Foresight tuned first |
| 5. Curve Test | Follows a curve out and back | Needs Foresight tuned first |
| 6. Hold Test | Holds 0,0. Push the robot and it should come back. | Needs Foresight tuned first |

Order: **1 → 2 → reinstall → 3 → Foresight Tuner on the webpage → reinstall → 4, 5, 6.**

The **Foresight** tuner (speed, braking and gains) is **not** in Pedro Tuner. It only runs from the
AutoTune webpage below, so you need the laptop on the robot's Wi-Fi for that one step.
If the robot skids or barely turns during the Pinpoint spin, change `SPIN_POWER` at the top of
`PedroTuner.java`.

## How to tune (do this in order)

AutoTune is a **webpage the robot hosts**. The tuners do **not** show up in the Driver Hub OpMode list.

1. Build and install the code on the Control Hub (the usual Run ▶ button in Android Studio).
2. Connect your laptop to the **robot's Wi-Fi** (the same network the Driver Hub uses).
3. Open **http://192.168.43.1:10158** in a browser.
4. Pick a procedure and follow the steps on the page. Start/stop happens on the page and on the Driver Hub.
5. When it finishes, open the **Java** tab, copy the generated config, and paste it over the matching
   config in `Constants.java`.
6. **Rebuild and reinstall** before the next step. The next tuner uses what you just pasted.

| # | Procedure | What you do | Paste the result into |
|---|---|---|---|
| 1 | **Mecanum Tuner** | Type the 4 motor names. Each wheel spins in turn; say whether it went forward or backward. | `drivetrainConfig` |
| 2 | **Pinpoint Tuner** | Name `odo`, pod type Four Bar. Push the robot **forward**, then **left**. For offsets, pick Automatic (it spins itself for 5 s) or Manual (turn it 180° counterclockwise by hand). | `localizerConfig` |
| 3 | **Foresight Tuner** | Needs about **4 ft of clear space forward and to the LEFT**. The robot drives, brakes and spins by itself through about 10 steps. Keep a hand near STOP. | `foresightConfig` |
| 4 | **Tests** | Check it: **Odometry Test** (auto check), **Line Test**, **Curve Test**, **Hold Test** (push the robot; it should fight back), **Localization/Driving/Pose**. | nothing |

When you paste the Mecanum Tuner result, keep the line `c.manualBrakeMode.set(true);` in `drivetrainConfig`.

**Pinpoint wiring check (from the Pedro docs):** plug the Pinpoint into an I2C port **other than 0**,
sticker side up, forward pod in **X**, strafe pod in **Y**.

---

## How to use Pedro in your code

### Autonomous (see `PedroExampleAuto.java`)
```java
Follower follower = Constants.create(hardwareMap);     // in init()
PoseFactory p = PoseFactory.degrees();
Pose start = p.of(0, 0, 0), score = p.of(36, 24, 90);
follower.setPose(start);                                // where the robot really starts

Path toScore = line(start, score).linear(start, score);              // straight line
// curve(start, control, score) makes a Bézier curve instead

follower.follow(toScore);       // start a path
follower.update();              // EVERY loop, no exceptions
follower.following();           // true while still on the path, false when done
follower.pose();                // x, y in inches, heading in RADIANS
```

Heading options on a path: `.linear(a, b)` turns smoothly from a to b, `.constant(heading)` keeps one
heading, and leaving it off faces the direction of travel.

**Coordinates:** +x is forward (at the start pose), +y is left, heading is counterclockwise-positive.
That is the same as your `Odometry` class.

### TeleOp (optional)
```java
follower.manual(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
follower.update();
```
For field-centric: `ManualDrive.fieldCentric(fwd, lat, turn, follower.pose().heading())`.
`ManualDrive.driveOrHold(follower, ...)` holds position when you let go of the sticks.
**Don't** also call `Drivetrain.run()` in the same OpMode. Both would fight over the motors.

### Carry the pose from auto to TeleOp
Save `follower.pose()` into a `public static Pose` field in `stop()` of your auto, and call
`follower.setPose(thatPose)` in TeleOp's `start()`.

---

## Troubleshooting

- **"odo" not found / wrong type:** on the Driver Hub, set "odo" to type goBILDA Pinpoint Odometry
  Computer in the active robot configuration.
- **Robot drives the wrong way or spins in Tests.** Re-run the Mecanum Tuner, then the Pinpoint Tuner.
- **Pose drifts or rotates wrong.** Re-run the Pinpoint Tuner and check the wiring above.
- **Paths overshoot.** You're still on the placeholder Foresight values. Run the Foresight Tuner.
- **Gradle sync fails on `com.pedropathing`.** Check that the `repo.dairy.foundation` line is in
  `build.dependencies.gradle` and that the laptop has internet for the first sync.
