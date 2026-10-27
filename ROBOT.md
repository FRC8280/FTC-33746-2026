# Sample FTC Robot: Pedro Pathing 3 + Ivy + Turtle Tracer

Built on the [Pedro Pathing Quickstart](https://github.com/Pedro-Pathing/Quickstart) (FTC SDK 12.0, 2026-27 season).

| Library | Version | Why |
|---|---|---|
| Pedro Pathing (`revhub`, `tuning`) | 3.0.2 / 1.0.1 | Path following, Pinpoint localizer, tuning web page |
| Ivy (`com.pedropathing.ivy:core` + `:pedro`) | 1.1.1 | Command scheduler. **1.1.x is the Pedro 3 build.** The old `com.pedropathing:ivy:1.0.0` only works with Pedro 2 |
| TurtleTracerLib | v3.0.4 (JitPack) | Loads `.turt` files and runs event markers in Turtle Tracer exports |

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
opmodes/                      TeleOp Blue / Red, Limelight Tag Test
autos/TurtleTracerAuto.java   base class for every auto
autos/paths/                  put Turtle Tracer exports here
vision/LimelightCamera.java   Limelight 3A AprilTag reader (test OpMode only for now)
```

## Robot configuration names

| Type | Name | Notes |
|---|---|---|
| Motor | `leftFront`, `rightFront`, `leftBack`, `rightBack` | Drive. Directions are set by the Mecanum Tuner |
| Motor | `intake` | Positive power pulls game pieces in |
| Motor | `catapult1`, `catapult2` | Positive power launches |
| Servo | `extractorLeft`, `extractorRight` | Right one is reversed in code |
| I²C | `pinpoint` | goBILDA Pinpoint Odometry Computer |
| I²C | `prism` | "goBILDA® Prism RGB LED Driver" (optional: the code runs without it) |
| Ethernet | `limelight` | Limelight 3A |

Every motor has an encoder. Drive encoders are shown in telemetry (Pedro uses the Pinpoint for position).
The intake runs `RUN_USING_ENCODER` so it holds speed under load. The catapult uses its encoders to know when the throw is done.

## Driver controls (gamepad 1)

| Input | Action |
|---|---|
| Left stick / right stick X | Drive, strafe / turn |
| Left trigger | Intake (analog) |
| Left bumper | Toggle the flower extraction bar |
| Right trigger | Fire the catapult (launch, retract, hold). One shot per pull: release before firing again |
| Options | Reset heading (when `DriveSubsystem.FIELD_CENTRIC = true`) |

LEDs: alliance color = idle, green pulse = intaking, yellow = bar down, orange blink = firing.

**The catapult arm must be fully down when you press START**, because that is when its encoders are zeroed.
If it's up during init, push it down by hand before pressing START. No restart is needed.
Tune `LAUNCH_TICKS` and `HOME_TICKS` in `ShooterSubsystem`: start TeleOp with the arm down, then move the arm by hand
(the hold power is small) and read the catapult ticks in telemetry.

## Tuning the drive for autonomous

1. Connect to the robot's Wi-Fi and open the Pedro tuning page from the Robot Controller web interface.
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
   @Autonomous(name = "Blue Close", group = "Competition", preselectTeleOp = "TeleOp Blue")
   public class BlueClose extends TurtleTracerAuto {
       protected Alliance alliance() { return Alliance.BLUE; }

       protected Command routine(Robot robot) throws Exception {
           return new BlueClosePaths(robot.drive.follower(), hardwareMap).command();
       }
   }
   ```

   To add actions before or after the paths, wrap the export:
   `sequential(new BlueClosePaths(...).command(), robot.shooter.fire())`.

### Event marker names

Type these exactly as marker names in Turtle Tracer. They are registered before your export is built.

| Marker | Does |
|---|---|
| `intakeOn` / `intakeOff` / `intakeReverse` | Intake roller |
| `extractorDown` / `extractorUp` | Flower extraction bar |
| `fire` | One full catapult shot |

To add one, call `NamedCommands.registerCommand("name", () -> ...)` in that subsystem's `registerNamedCommands()`.

`autos/paths/SampleAutoPaths.java` is an example of what the export looks like, with markers. Its poses are placeholders.
`autos/HandWrittenIvyAuto.java` shows the same kind of auto written by hand with subsystem commands.

## Limelight 3A

`opmodes/LimelightTagTest` ("Limelight Tag Test") prints every AprilTag in view: ID, family, angles, and area.
It doesn't move the robot and doesn't use botpose or localization. The Limelight is not part of `Robot`,
TeleOp, or any auto. Set up an AprilTag pipeline in slot 0 in the Limelight web UI first.
