package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.turtletracerlib.pathing.NamedCommands;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LedSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.Alliance;

import java.util.Arrays;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * Builds every subsystem and runs the parts of the loop that are the same in TeleOp and Auto.
 *
 * Every OpMode loop should do, in this order:
 * <pre>
 * robot.clearBulkCache();
 * Scheduler.execute();   // commands set motor powers
 * robot.periodic();      // follower.update(), LEDs
 * robot.telemetry();
 * </pre>
 */
public class Robot {
    /**
     * What the last Auto left for the next TeleOp. Static fields live until the Robot Controller
     * app restarts, so TeleOp clears them once it has started: a second TeleOp run must not start
     * from where the first one ended.
     *
     * Two alliances are kept because one set of paths can run from either side of the field:
     *   pathSide  the side the Auto's paths are drawn for. The pose is in that side's coordinates,
     *             so the field-centric heading handoff uses this.
     *   alliance  the alliance the robot is actually on (the LED color and the AprilTag filter).
     */
    private static Pose autoEndPose = null;
    private static Alliance autoEndPathSide = null;
    private static Alliance autoEndAlliance = null;

    public static void saveAutoEnd(Pose pose, Alliance pathSide, Alliance alliance) {
        autoEndPose = pose;
        autoEndPathSide = pathSide;
        autoEndAlliance = alliance;
    }

    /** The pose the last Auto ended at, or (0, 0, 0) if there is none. Doesn't clear it. */
    public static Pose autoEndPose() {
        return autoEndPose != null ? autoEndPose : Pose.zero();
    }

    /** The side the last Auto's paths are drawn for, or null if no Auto has been recorded. */
    public static Alliance autoEndPathSide() {
        return autoEndPathSide;
    }

    /** The alliance the last Auto ran for (its LED color), or null if no Auto has been recorded. */
    public static Alliance autoEndAlliance() {
        return autoEndAlliance;
    }

    /**
     * Call after START, not in init, so re-initializing TeleOp (INIT, stop, INIT again)
     * still gets what the Auto recorded.
     */
    public static void clearAutoEnd() {
        autoEndPose = null;
        autoEndPathSide = null;
        autoEndAlliance = null;
    }

    public final DriveSubsystem drive;
    public final IntakeSubsystem intake;
    public final ShooterSubsystem shooter;
    public final LedSubsystem leds;
    public final VisionSubsystem vision;

    private final List<Subsystem> subsystems;
    private final List<LynxModule> hubs;
    private final Telemetry telemetry;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry, Alliance alliance, Pose startPose) {
        // Everything Robot reports goes to both the Driver Station and the Panels dashboard.
        this.telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        // Read every motor encoder on a hub in one bulk read per loop instead of one read per call.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        drive = new DriveSubsystem(hardwareMap, startPose);
        intake = new IntakeSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        leds = new LedSubsystem(hardwareMap, alliance);
        vision = new VisionSubsystem(hardwareMap, alliance);
        subsystems = Arrays.asList(drive, intake, shooter, leds, vision);
    }

    /** The alliance the robot is really on: the LED color and the AprilTag the camera looks for. */
    public void setAlliance(Alliance alliance) {
        leds.setAlliance(alliance);
        vision.setAlliance(alliance);
    }

    /**
     * Register every subsystem's Turtle Tracer named commands. Call this BEFORE building an
     * exported auto: the export looks the names up in its constructor.
     */
    public void registerNamedCommands() {
        // NamedCommands is static and outlives the OpMode, so drop the last OpMode's commands
        // (they point at old hardware objects).
        NamedCommands.clearAllCommands();
        for (Subsystem subsystem : subsystems) {
            subsystem.registerNamedCommands();
        }

        // A marker that needs two subsystems. "fireIfTag" shoots once our HIVE tag is confirmed
        // and has stopped moving (the CELL finished tipping), or after VisionSubsystem.FIRE_IF_TAG_WAIT_MS if it never shows, so the robot
        // is always empty before it goes to intake. The sequence doesn't wait on it: put it at the
        // start of a Turtle Tracer wait about 1 s longer than FIRE_IF_TAG_WAIT_MS so the robot stays
        // put until the late shot is out.
        NamedCommands.registerCommand("fireIfTag", () -> vision.waitForTag(
                VisionSubsystem.FIRE_IF_TAG_WAIT_MS,
                sequential(vision.waitForTagStill(), instant(() -> shooter.markerShot().schedule())),
                instant(() -> shooter.markerShot().schedule())).schedule());

        // "shakePollen" rocks the bar and the robot for IntakeSubsystem.SHAKE_AUTO_MS. The sequence
        // doesn't wait on it, so put it at the start of a Turtle Tracer wait at least that long
        // (on a path, only the bar shakes).
        NamedCommands.registerCommand("shakePollen", () -> shakePollen().schedule());
    }

    /**
     * For Autos: rock the extraction bar servos and the robot for IntakeSubsystem.SHAKE_AUTO_MS to
     * shake pollen loose, then put both back. Use it between exports, like fireOnTip():
     * {@code sequential(part1.command(), robot.shakePollen(), part2.command())}.
     * The sizes are tunable: IntakeSubsystem.SHAKE_SERVO_*, DriveSubsystem.SHAKE_DRIVE_*.
     */
    public Command shakePollen() {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    startShake();
                })
                .setDone(() -> timer.milliseconds() >= IntakeSubsystem.SHAKE_AUTO_MS)
                .setEnd(endCondition -> stopShake());
    }

    /** TeleOp: shake while the button is held, stop on release. */
    public Command shakePollenWhileHeld(BooleanSupplier button) {
        return infinite(() -> {
            boolean held = button.getAsBoolean();
            if (held && !intake.isShaking()) {
                startShake();
            } else if (!held && intake.isShaking()) {
                stopShake();
            }
        }).setEnd(endCondition -> stopShake());
    }

    private void startShake() {
        intake.startShake();
        drive.startShake();
    }

    private void stopShake() {
        intake.stopShake();
        drive.stopShake();
    }

    /**
     * For Autos: shoot once our HIVE tag is confirmed (the partner tipped it) and has stopped moving
     * (VisionSubsystem.waitForTagStill: the CELL finished tipping, or TAG_STILL_TIMEOUT_MS), or after
     * VisionSubsystem.FIRE_IF_TAG_WAIT_MS if it never shows, then end as soon as the ball is out.
     * Put it between two Turtle Tracer exports so the robot leaves the moment it has shot:
     * {@code sequential(part1.command(), robot.fireOnTip(), part2.command())}.
     */
    public Command fireOnTip() {
        return fireOnTip(VisionSubsystem.FIRE_IF_TAG_WAIT_MS);
    }

    /**
     * Same as {@link #fireOnTip()}, but waits {@code flipWaitMs} for the flip (for the first tag to
     * show) before it shoots anyway, so each Auto can fit the wait to its own timing.
     */
    public Command fireOnTip(double flipWaitMs) {
        return sequential(
                vision.waitForTag(flipWaitMs, vision.waitForTagStill(), instant(() -> { })),
                instant(() -> shooter.markerShot().schedule()),
                shooter.waitForBallOut());
    }

    /** Call once right after building the Robot, during INIT. Moves servos only. */
    public void init() {
        for (Subsystem subsystem : subsystems) {
            subsystem.init();
        }
    }

    public void clearBulkCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    public void start() {
        for (Subsystem subsystem : subsystems) {
            subsystem.start();
        }
    }

    public void periodic() {
        for (Subsystem subsystem : subsystems) {
            subsystem.periodic();
        }
        leds.show(statusPattern());
    }

    private boolean tagStatusLeds = false;

    /**
     * TeleOp turns this on: the LEDs show what the camera sees (yellow no tag, green tag in view,
     * blinking green locked on) in place of the intake / bar colors. The orange catapult blink still wins.
     * Ignored with no Limelight configured.
     */
    public void showTagStatusOnLeds(boolean on) {
        tagStatusLeds = on;
    }

    /** What the LEDs should show, most important first. */
    private LedSubsystem.Pattern statusPattern() {
        if (!shooter.isReady()) return LedSubsystem.Pattern.FIRING;
        if (tagStatusLeds) {
            switch (vision.tagStatus()) {
                case LOCKED: return LedSubsystem.Pattern.TAG_LOCKED;
                case SEEN:   return LedSubsystem.Pattern.TAG_SEEN;
                case NONE:   return LedSubsystem.Pattern.TAG_NONE;
                default:     break; // no camera: the usual patterns below
            }
        }
        if (intake.extractorPosition() == IntakeSubsystem.Extractor.FILTER) return LedSubsystem.Pattern.FILTERING;
        if (intake.extractorPosition() == IntakeSubsystem.Extractor.DOWN) return LedSubsystem.Pattern.EXTRACTOR_DOWN;
        if (intake.isRunning()) return LedSubsystem.Pattern.INTAKING;
        return LedSubsystem.Pattern.ALLIANCE;
    }

    public void stop() {
        for (Subsystem subsystem : subsystems) {
            subsystem.stop();
        }
    }

    public void telemetry() {
        for (Subsystem subsystem : subsystems) {
            subsystem.telemetry(telemetry);
        }
        telemetry.update();
    }
}
