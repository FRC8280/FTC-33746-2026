# Sample FTC Robot: Pedro Pathing 3 + Ivy + Turtle Tracer

Built on the [Pedro Pathing Quickstart](https://github.com/Pedro-Pathing/Quickstart) (FTC SDK 12.0, 2026-27 season).

| Library | Version | Why |
|---|---|---|
| Pedro Pathing (`revhub`, `tuning`) | 3.0.2 / 1.0.1 | Path following, Pinpoint localizer, tuning web page |
| Ivy (`com.pedropathing.ivy:core` + `:pedro`) | 1.1.1 | Command scheduler. **1.1.x is the Pedro 3 build.** The old `com.pedropathing:ivy:1.0.0` only works with Pedro 2 |
| TurtleTracerLib | v3.1.1 (JitPack) | Loads `.turt` files and runs event markers in Turtle Tracer exports |
| Sloth (`dev.frozenmilk.sinister:Sloth`) + Load plugin | 0.3.2 | Fast deploys. Pedro's tuning library already depends on it |
| Panels, Sloth build (`com.bylazar.sloth:fullpanels`) | 0.3.2+1.0.13 | Dashboard: telemetry, graphs, live-editable values |

## Code layout (`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`)

```
Robot.java                    builds the subsystems, bulk caching, LED status, named commands
pedro/Constants.java          drivetrain, Pinpoint, and Foresight config: paste tuner output here
pedro/Tuning.java             registers the tuners on the Pedro tuning page
subsystems/
  DriveSubsystem.java         mecanum + Pinpoint through the Pedro Follower
  IntakeSubsystem.java        intake motor + 2 flower-extraction-bar servos
  ShooterSubsystem.java       2-motor catapult (Everybot style, encoder-driven shot)
  LedSubsystem.java           goBILDA Prism RGB LEDs
prism/                        goBILDA's official Prism driver (MIT), unchanged except the package name
util/GamepadControls.java     every driver control in one list (continuous + on-press)
opmodes/MainTeleOp.java       the TeleOp: alliance and heading come from the last Auto
opmodes/test/                 bring-up test OpModes (see "Bring-up order")
autos/TurtleTracerAuto.java   base class for every auto
autos/paths/                  put Turtle Tracer exports here
vision/LimelightCamera.java   Limelight 3A AprilTag reader
subsystems/VisionSubsystem.java  the Limelight, filtered to the alliance's AprilTag
```

## Robot configuration names

| Type | Name | Notes |
|---|---|---|
| Motor | `leftFront`, `rightFront`, `leftBack`, `rightBack` | Drive: goBILDA 5203, 13.7:1, 435 RPM. Directions are set by the Mecanum Tuner |
| Motor | `intake` | goBILDA 5203, 13.7:1, 435 RPM (384.5 ticks/rev). Positive power pulls game pieces in |
| Motor | `catapult1`, `catapult2` | goBILDA 5203, 26.9:1, 223 RPM (751.8 ticks/rev). Positive power launches |
| Servo | `extractorLeft`, `extractorRight` | Right one is reversed in code. Three positions per servo in `IntakeSubsystem`: `LEFT_UP` / `LEFT_DOWN` / `LEFT_FILTER` and `RIGHT_UP` / `RIGHT_DOWN` / `RIGHT_FILTER` |
| I²C | `pinpoint` | goBILDA Pinpoint Odometry Computer |
| I²C | `prism` | "goBILDA® Prism RGB LED Driver" (optional: the code runs without it) |
| Ethernet | `limelight` | Limelight 3A |

Set all seven motors to the **GoBILDA 5202/3/4 series** motor type in the Robot Configuration. That is the only
goBILDA 5203 type in SDK 12. Its top encoder speed (about 2,786 ticks/s) matches both the 435 RPM and 223 RPM
versions, because the encoder is on the motor before the gearbox. So the intake's speed control is scaled correctly.

Every motor has an encoder. Drive encoders are shown in telemetry (Pedro uses the Pinpoint for position).
The intake runs `RUN_USING_ENCODER` so it holds speed under load. The catapult uses its encoders (and motor current while homing)
for every stage of a shot.

## Bring-up order

Each test OpMode is in the **Test** group on the Driver Station, numbered in order, with its controls and
what to check written at the top of its file and shown on screen.

| OpMode | What it checks |
|---|---|
| **1. Hardware Check** | Every name above against the Robot Configuration, all at once: OK / MISSING / WRONG TYPE. Then live encoder counts for every motor and the Pinpoint pods. Nothing moves |
| **2a. Drive Test** | One wheel at a time (X / Y / A / B): right wheel, spins forward, encoder counts up. Then stick driving and the odometry pose, before any Pedro tuning |
| **2b. Intake Test** | Roller in / out, bar toggles, and dpad nudges (right bumper picks both, left or right servo) to find each servo's UP / DOWN / FILTER without redeploying |
| **2c. LED Test** | Steps through every LED pattern and both alliance colors |
| **2d. Shooter Test** | Arm starts free to move by hand. Zero (Y), jog (right stick), home (Share), and single shots. Shows ticks, speed, amps while moving vs. on the stop, and the highest point of each shot |
| **3. Pedro tuning** | The Pedro tuning web page (below) |
| **4. Autos** | "Hand-Written Ivy Auto" first, then Turtle Tracer autos |
| **5. Limelight Tag Test** | AprilTags in view (see Limelight 3A below) |

Numbers found in a test only last for that run. Copy them into the code when they're right.

## Panels and Sloth

**Panels** is a web dashboard: with the laptop on the robot's Wi-Fi, open <http://192.168.43.1:8001>.
- Everything `Robot` puts in telemetry (TeleOp and Auto) shows there as well as on the Driver Station.
  The test OpModes only use the Driver Station.
- **Configurables:** every tuning value in `IntakeSubsystem`, `ShooterSubsystem`, `LedSubsystem`, `DriveSubsystem`,
  `MainTeleOp`, the Drive Test, and the Shooter Test can be changed live from Panels while an OpMode runs,
  for example `LAUNCH_TICKS`, `LEFT_FILTER`, `HOME_CURRENT_AMPS`, `FIRE_TRIGGER_RELEASE`.
  **Changes made in Panels are lost when the app restarts.** Copy the good values into the code.
  (These are the classes marked `@Configurable`. `pedro/Constants` isn't: paste tuner output there instead.)

**Sloth** makes deploys take seconds instead of reinstalling the whole app. It also has to be set up for Panels
to work in this project, because Pedro's tuning library already uses Sloth. That's why this uses the Sloth build of
Panels: don't swap it for the regular `com.bylazar:fullpanels`. One-time setup in Android Studio:
1. Deploy once the normal way (the green Run button), after syncing Gradle.
2. *Run → Edit Configurations → + → Gradle*, task `deploySloth`. Save.
3. Edit the normal **TeamCode** run configuration: under *Before launch*, add a Gradle task `removeSlothRemote`
   (Gradle project `:TeamCode`) and move it to the top. Save.
4. From now on, use the `deploySloth` configuration for code changes, and the normal TeamCode one when you
   change Gradle files, add libraries, or something seems stuck.

Sloth only hot-reloads code in `TeamCode`. If uploads ever stop taking effect, deploy with the normal TeamCode
configuration (which runs `removeSlothRemote` first). Sloth's README has the details and screenshots.

## Driver controls (gamepad 1)

| Input | Action |
|---|---|
| Left stick / right stick X | Drive, strafe / turn |
| Left trigger | Hold: intake at a set speed (`INTAKE_POWER`). Counts as held past 20% (`INTAKE_TRIGGER_PRESS`). The bar tilts from UP toward DOWN by `LEFT_INTAKE_TILT` / `RIGHT_INTAKE_TILT` (0.03 each, set per servo) while the intake pulls in, in TeleOp and Auto (`intakeOn`) |
| Left bumper | Hold: bar DOWN **and the intake runs** (`INTAKE_POWER`). Release: bar back UP, intake stops |
| Right bumper | Hold: intake in reverse (`REVERSE_POWER`), to clear a jam. Wins over the left trigger and left bumper |
| X (Square) | Turn to face this alliance's AprilTag (PID, see "Aim at the AprilTag" below). The left stick still drives. Right stick past 20% cancels it |
| Right trigger | Fire with **4 balls** loaded (launch, retract, hold). One shot per pull: counts as pulled past 50%, and must be let out below 20% before it can fire again (`FIRE_TRIGGER_PRESS` / `FIRE_TRIGGER_RELEASE` in `MainTeleOp`) |
| Y / B / A | Fire with **3 / 2 / 1** balls loaded: a little less power for a lighter load |
| Options | Field-centric only: make "forward" the way the robot faces now |
| Share | Re-home the catapult |
| Dpad down | Hold: shake pollen loose. The bar servos rock and the robot rocks forward / back in place (see "Shake pollen loose" below). The sticks do nothing while it's held; release to drive again |

A control already held when START is pressed is ignored until it is released and pressed again.
X, Y and A also have jobs before START (below); those only work before START.

**Park warning:** the controller rumbles for one second with 15 s left in the driver period, and the
Driver Station shows "Time left" (with PARK after the warning). The clock starts at START, so press START
when the driver period begins. `TELEOP_LENGTH_SEC` (120), `PARK_WARNING_SEC` (15) and `PARK_RUMBLE_MS`
are in `MainTeleOp` (Panels).

The extraction bar moves to UP at INIT, in TeleOp and every Auto, so it holds the starting configuration.
Nothing else moves until START.

Printable control sheets: `docs/33746-Driver-Controls.pdf` (Xbox-style), `docs/33746-Driver-Controls-PS4.pdf` and `docs/33746-Driver-Controls-PS5.pdf` (DualSense).

### Alliance and heading

Every Auto records its final pose and two alliances when it ends, including when it's stopped early:

- **Path side:** the side its paths are drawn for (`alliance()` in the Auto). The pose is in that side's
  coordinates, even when the same paths run from the other side of the field. Only the heading handoff uses it.
- **Alliance:** the alliance the robot is really on: the LED color and the AprilTag to aim at. It starts
  as the path side; **X (red) / Y (blue) during the Auto's init** change it without changing the paths.

The TeleOp init screen shows both. Before START:

| Input | Action |
|---|---|
| X (square on a PS controller) | Alliance = red (LED color only; the heading handoff doesn't change) |
| Y (triangle) | Alliance = blue (LED color only) |
| A (cross) | Use / ignore the heading the Auto recorded |

Driving is field-centric by default (`DriveSubsystem.FIELD_CENTRIC`):

- **Heading from an Auto:** "forward" is `BLUE_DRIVER_FORWARD_DEG` or `RED_DRIVER_FORWARD_DEG` in `MainTeleOp`, picked by
  the Auto's **path side**: the Pedro field heading pointing away from that side's driver. Red drivers stand at the x = 0 edge of the Turtle Tracer field, so red is 0°. Blue drivers stand at x = 144, so blue is 180°.
- **No heading (no Auto, or ignored with A):** "forward" is the way the robot faces at START, so point it away from the driver.
  The alliance shows as Blue until X or Y is pressed.

Options re-sets "forward" during the match. TeleOp clears the recording at START, so a second TeleOp run starts with no heading.
Restarting the Robot Controller app also clears it.

LEDs in **TeleOp** (after START) show the AprilTag:

| LEDs | Meaning |
|---|---|
| Yellow | None of our alliance's tags in view |
| Green | Tag in view |
| Blinking green (hard on/off) | Locked on: within 5° of the aim point (`LOCK_TOLERANCE_DEG` in `VisionSubsystem`), so a shot now is lined up |
| Orange blink | Catapult busy (shooting or homing) **or not homed**. Wins over the tag colors. Steady orange blink with nothing happening means homing failed; press Share |

A tag that drops out for a single frame still counts as seen for `TAG_LOST_HOLD_MS` (250 ms), so the lights don't flicker.
With no Limelight configured, TeleOp falls back to the Auto colors below.

LEDs in **Auto**: alliance color = idle, green pulse = intaking, yellow = bar down, purple = bar at FILTER,
orange blink = catapult busy or not homed.
During an Auto's init the LEDs show that Auto's alliance color, a quick check that the right Auto is selected.

### Catapult

At START the catapult **homes itself**: it drives the arm down at `HOME_POWER` (full power: it has to pull the arm
back past center against the rubber bands) until the arm is pressing on its bottom stop, then zeros the encoders there.
The stop is detected when the encoders stop moving. (Current detection is still there, but `HOME_CURRENT_AMPS` is set
above anything a motor can draw: with the bands on, the current while moving was too close to the current on the stop.)
If the arm doesn't stop within `HOME_TIMEOUT_MS`, it doesn't zero, refuses to fire, and telemetry shows `NOT HOMED`.

**Watch for brownouts.** Homing at START is a full-power stall into the bottom stop, about 18 A for both motors, for a
quarter second. A weak battery or a loose power connector can make the hub lose power there, which resets the encoders
mid-move. If the Driver Hub shows "Control Hub reported a temporary complete power loss", check the battery and wiring.

Each shot: launch up to `LAUNCH_TICKS` at the power for how many balls are loaded (`LAUNCH_POWER_4_BALLS` …
`LAUNCH_POWER_1_BALL`), retract until the arm is below `HOME_TICKS` (full power: `RETRACT_POWER` above
`SLOWDOWN_TICKS`, `RETRACT_SLOW_POWER` below it), then hold at `HOLD_POWER` (0: the bands are over center and
hold the arm down). Autos and the `fire` marker always use the 4-ball power, since nothing tells the robot what's loaded.
Every stage also stops as soon as the encoders show the arm has stalled (powered but not moving),
so a jam or a target past the hard stop can't hold the motors at full power. "Catapult last stage" in telemetry
says why the last stage ended: `TARGET`, `STALLED`, or `TIMEOUT`.

The arm position is whichever encoder reads further up, so one loose encoder cable doesn't cause an over-throw.
Telemetry warns when the two encoders disagree.

Tuning, all in `ShooterSubsystem`:
- `LAUNCH_TICKS`, `SLOWDOWN_TICKS`, `HOME_TICKS`: in the Shooter Test, move the arm by hand and read the ticks.
  The top stop is at about 159 ticks. After each shot, "highest point" shows how far the arm went.
- `LAUNCH_POWER_3_BALLS`, `_2_BALLS`, `_1_BALL`: tune with real balls in Panels while shooting.
- `HOME_CURRENT_AMPS` (20 A): leave it high so only stall detection ends homing. To use current detection again,
  press Share in the Shooter Test, compare "amps while moving" with "amps on the stop", and set it between them.
- Telemetry shows the arm angle next to the ticks (751.8 ticks per output-shaft turn). If the arm is geared off the
  motor shaft, set `ARM_GEAR_RATIO` so the angle reads right. The code itself only uses ticks.
- `STALL_VELOCITY`, `STALL_TIME_MS`: if shots end early with `STALLED`, lower `STALL_VELOCITY` or raise `STALL_TIME_MS`.

## Tuning the drive for autonomous

1. Connect to the robot's Wi-Fi and open the Pedro tuning page at <http://192.168.43.1:10158> (Control Hub address).
2. Run the tuners in order. Each one prints code to paste into `pedro/Constants.java`:
   1. **Mecanum Tuner**: motor names and directions (`drivetrainConfig`)
   2. **Pinpoint Tuner**: pod directions and offsets (`localizerConfig`)
   3. **Foresight Tuner**: velocities, braking, and translational and heading gains (`foresightConfig`)
   4. **Tests**: Localization and Odometry first, then Line, Curve, and Hold
3. `foresightConfig` ships with **placeholder** values so the project builds. Don't run an auto until step 2.3 is done.

Keep the robot still while it initializes: the Pinpoint recalibrates its IMU at init.

## Adding an autonomous from Turtle Tracer

1. In Turtle Tracer: **Export Code → Sequential → Ivy, Java**, package `org.firstinspires.ftc.teamcode.autos.paths`.
   Constants class: `org.firstinspires.ftc.teamcode.pedro.Constants` (the default).
2. Save the exported class in `autos/paths/`.
   If you export **without** "hardcode values", also copy the `.turt` file to `TeamCode/src/main/assets/AutoPaths/`.
3. Copy `autos/BlueSampleAuto.java`, rename it, and return your export:

   ```java
   @Autonomous(name = "Blue Close", group = "Competition", preselectTeleOp = "TeleOp")
   public class BlueClose extends TurtleTracerAuto {
       protected Alliance alliance() { return Alliance.BLUE; }

       protected Command routine(Robot robot) throws Exception {
           return new BlueClosePaths(robot.drive.follower(), hardwareMap).command();
       }
   }
   ```

   To add actions before or after the paths, wrap the export:
   `sequential(new BlueClosePaths(...).command(), robot.shooter.fire())`.
   This is safe to mix with `fire` markers. `TurtleTracerAuto` runs the routine without reserving any subsystem,
   and `fire()` skips a shot if another one is already in progress. Shots at the very start wait for homing,
   both `robot.shooter.fire()` in the routine and `fire` markers.
   Each `fire` marker is one shot: a marker that comes while another marker's shot is running waits for it to finish.
   A marker that comes while the routine's own `robot.shooter.fire()` is mid-shot is skipped, so don't overlap the two.

   The auto's init screen lists every registered marker name. A marker whose name isn't on that list does nothing.

### Event marker names

Type these exactly as marker names in Turtle Tracer. They are registered before your export is built.

| Marker | Does |
|---|---|
| `intakeOn` / `intakeOff` / `intakeReverse` | Intake roller |
| `extractorDown` / `extractorFilter` / `extractorUp` | Flower extraction bar to DOWN, FILTER (pollen only), or UP |
| `fire` | One full catapult shot, at the 4-ball power |
| `fireIfTag` | Shoots once our HIVE tag is confirmed and has stopped moving (see below), or after `FIRE_IF_TAG_WAIT_MS` (15000, in Panels) if it never shows. Always one shot |
| `shakePollen` | Rocks the bar and the robot for `SHAKE_AUTO_MS` (1500) to shake pollen loose. Put it at 0 on a wait at least that long; on a path only the bar shakes |

To add one, call `NamedCommands.registerCommand("name", () -> ...)` in that subsystem's `registerNamedCommands()`.

`autos/paths/SampleAutoPaths.java` is an example of what the export looks like, with markers. Its poses are placeholders.
`autos/HandWrittenIvyAuto.java` shows the same kind of auto written by hand with subsystem commands.

### Shake pollen loose (dpad down, `shakePollen`)

Getting pollen out of a flower needs the flower and the robot placed just right. The shake rocks the
extraction bar servos a little either side of where they are and rocks the robot forward and back in
place, holding its heading, to knock it loose. Hold the bar DOWN (left bumper) while you shake.
Testing showed the robot rocking 0.25–0.5 in is what works, so the bar rocking is off (amplitude 0).

- TeleOp: hold dpad down. Auto: the `shakePollen` marker, or between exports in Java:
  `sequential(part1.command(), robot.shakePollen(), part2.command())`. Both shake for `SHAKE_AUTO_MS`.
- When it ends, the bar goes back exactly to its position. In an Auto that was holding its pose, the
  robot goes back to holding the spot where the shake started.
- The Driver Station shows "Shake" with the swing the robot actually made (inches ahead of / behind the start).

Tune in Panels, with the robot on the field against a flower:

| Setting | Where | Default | Does |
|---|---|---|---|
| `SHAKE_SERVO_AMPLITUDE` | IntakeSubsystem | 0 (off) | Servo swing either side, in servo units (0.01 is about 3° on a 300° servo). 0 = bar still |
| `SHAKE_SERVO_PERIOD_MS` | IntakeSubsystem | 250 | Time for one full rock of the bar |
| `SHAKE_AUTO_MS` | IntakeSubsystem | 1500 | How long the Auto version shakes |
| `SHAKE_DRIVE_IN` | DriveSubsystem | 0.25 | Robot swing forward and back, in inches. 0 = robot still |
| `SHAKE_DRIVE_POWER` | DriveSubsystem | 0.3 | Drive power for each stroke. It drives until it's `SHAKE_DRIVE_IN` past the start, then reverses. Raise it if the swing on the Driver Station stays near 0 |
| `SHAKE_STROKE_TIMEOUT_MS` | DriveSubsystem | 400 | A stroke blocked by a wall or a flower reverses after this long anyway |

### Shoot only if the partner tips the HIVE (`waitForTag`)

`robot.vision.waitForTag(timeoutMs, ifSeen, ifTimedOut)` waits until one of our alliance's HIVE tags
is in view (they're under the CELLs, so they only show once a CELL tips toward us), then runs `ifSeen`.
If no tag shows up within `timeoutMs`, it runs `ifTimedOut` instead. Exactly one runs.

```java
sequential(
        robot.drive.follow(toWaitSpot),
        robot.vision.waitForTag(5000,
                robot.shooter.fire(),                                           // partner tipped it
                sequential(robot.drive.follow(toCloseSpot), robot.shooter.fire())))  // they missed
```

- The tag must stay in view for `TAG_CONFIRM_LOOPS` (3) loops in a row, so one stray frame doesn't count.
- At the waiting spot the Limelight must be pointed at where the tipped CELL's tags will be.
- The Driver Station shows "Tag wait" (waiting / tag seen / timed out).
- No Limelight configured = always times out, so the backup runs.
- In Java the backup can be a different path. In Turtle Tracer use the markers below instead.

**With Turtle Tracer, fastest: split the auto at the tip spot.** A Turtle Tracer wait is always a fixed
length in the export, and a marker can't end it early, so "shoot on the tip, then leave right away" lives
in Java between two `.turt` files:

```java
// Build part 2 first: each export sets the robot's pose, and part 1's start is the real one.
ScoreOneStartDownPart2 part2 = new ScoreOneStartDownPart2(robot.drive.follower(), hardwareMap);
ScoreOneStartDownPart1 part1 = new ScoreOneStartDownPart1(robot.drive.follower(), hardwareMap);
return sequential(part1.command(), robot.fireOnTip(), part2.command());
```

- `robot.fireOnTip()` shoots once the tag is confirmed **and has stopped moving**: the tags show as
  soon as the CELL starts to tip, so it waits until their center stays within `TAG_STILL_DEG` (0.5°)
  for `TAG_STILL_MS` (250 ms), or `TAG_STILL_TIMEOUT_MS` (15000 ms) after the tag showed if they never
  settle. The Driver Station "Tag wait" line says which. If no tag shows at all, it shoots after `FIRE_IF_TAG_WAIT_MS` (15000, in
  Panels). Either way it ends as soon as the arm finishes its launch stroke. The robot is
  always empty before part 2 goes to intake.
- Each Auto can set its own flip wait: `robot.fireOnTip(FLIP_WAIT_MS)`. Score One Start:Down uses 15000 and
  Clarkston Special 10000 (`FLIP_WAIT_MS` in each Auto class, in Panels; change it before INIT).
  `robot.fireOnTip()` with no number uses `FIRE_IF_TAG_WAIT_MS`.
- Part 2's start point must be exactly where part 1 ends. Move the waiting spot in both files.
- Turtle Tracer draws part 2's starting heading from its first path, so its preview may show the robot
  facing the wrong way at the start. On the robot it doesn't matter: part 1's pose carries over.
- `autos/ScoreOneStartDownAuto.java` is the working example.

**Simpler, slower: the `fireIfTag` marker.** It shoots as soon as a tag is confirmed, or at
`FIRE_IF_TAG_WAIT_MS` if not, but the sequence can't move on early. Put it at 0 on a wait about
1000 ms longer than `FIRE_IF_TAG_WAIT_MS` (16000 by default); the robot sits out the whole wait.

`autos/PartnerTipAuto.java` ("Partner Tip (Sample)") is a complete example with placeholder poses.
`WAIT_FOR_TIP_MS` is in Panels.

## Limelight 3A

**Configuration (web UI):** <http://limelight.local:5801/>, with the laptop on the robot's Wi-Fi. Pipelines,
exposure and camera settings are set there and saved on the Limelight itself, not in the robot code.

**To do: calibrate the Limelight.** It hasn't been calibrated yet.

`opmodes/test/LimelightTagTest` ("5. Limelight Tag Test") prints every AprilTag in view: ID, family, angles, and area.
It doesn't move the robot and doesn't use botpose or localization. Set up an AprilTag pipeline in slot 0 in
the Limelight web UI first.

`VisionSubsystem` is part of `Robot`. It starts the camera at INIT and only reports the AprilTags of the alliance
the robot is on. BIOBUZZ tags (Competition Manual §9.9) are 36h11, 3.25 in., in clusters of four on the bottom face
of each HIVE CELL, facing down toward the tiles:

| Alliance | Far side from audience | Audience side |
|---|---|---|
| Red (30–37) | 30–33 | 34–37 |
| Blue (38–45) | 42–45 | 38–41 |

The aim target is the center of the alliance's tags in view from one CELL, using only the two biggest
(`AIM_MAX_TAGS` in Panels): halfway between the raised pair, or the tag itself if only one is seen. A third tag
in view is ignored, and the Driver Station "Tags" line lists it as ignoring. If both CELLS' tags are in view,
the bigger cluster wins. The tags face down,
so the **Limelight must tilt up** enough to see the underside of the CELLS from where the robot shoots. The TeleOp
shows which tags are in view before START. Without a Limelight in the configuration the robot still runs; aiming
just never starts.

### Aim at the AprilTag (X / Square)

X (Square) starts it only if one of the alliance's tags is in view. The robot turns until the tag center is within
`AIM_TOLERANCE_DEG` (1°) of the crosshair, held for a few loops, then the right stick gets the turning back.
The left stick keeps driving the whole time. It also stops on: right stick past `AIM_ABORT_STICK` (20%), losing the
tag before the first reading, or `AIM_TIMEOUT_MS` (3 s). "Aim" in telemetry says how it ended.

How it works: a PID loop turns the robot to a target heading on the Pinpoint, which updates every loop. The camera
sets that target (heading now minus the tag's angle), refreshed whenever the robot turns slower than
`AIM_STILL_DEG_PER_SEC`, so older frames taken mid-turn can't pull it off. The last corrections near the target
come straight from the camera.

Tuning, all in `DriveSubsystem` (Panels):
1. If it turns **away** from the tag, set `AIM_CAMERA_SIGN` to -1.
2. `AIM_KP` first: raise it until it turns briskly; lower it if it swings past and back.
3. `AIM_KD` to stop an overshoot. `AIM_MIN_POWER` if it stalls a degree or two short.
4. Leave `AIM_KI` at 0 unless it always stops short.
5. If the shooter isn't lined up with the camera, set `AIM_OFFSET_DEG` to where the tag should sit when the shot is lined up.
