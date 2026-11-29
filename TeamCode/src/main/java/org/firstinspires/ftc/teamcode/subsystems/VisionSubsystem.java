package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;

import java.util.ArrayList;
import java.util.List;

/**
 * The Limelight 3A, filtered to the AprilTags of the alliance the robot is really on.
 *
 * BIOBUZZ (Competition Manual TU10, section 9.9): each alliance's HIVE has two CELLS, and the
 * bottom of each CELL carries a cluster of four 36h11 tags facing down toward the tiles.
 *   Red   30-33 (CELL on the far side from the audience), 34-37 (audience side)
 *   Blue  38-41 (audience side), 42-45 (far side)
 * Tags are numbered in fours, so a tag's cluster (CELL) is id / 4.
 *
 * The aim target is the center of one cluster: the plain average left/right angle of the
 * alliance's tags in view from the same CELL. With a side-by-side pair in view, that's halfway
 * between them; with a single tag, it's that tag. The tags face down, so from the floor the cluster you see is
 * under the CELL tipped up, the one to launch into. If both are in view, the bigger one wins.
 * The other alliance's tags are ignored.
 *
 * The alliance comes from the TeleOp / Auto init buttons (X red, Y blue) through
 * {@link org.firstinspires.ftc.teamcode.Robot#setAlliance}. With no Limelight in the
 * Robot Configuration this does nothing and reports no tag, so the rest of the robot still runs.
 */
@Configurable
public class VisionSubsystem implements Subsystem {
    public static int RED_FIRST_TAG = 30;
    public static int RED_LAST_TAG = 37;
    public static int BLUE_FIRST_TAG = 38;
    public static int BLUE_LAST_TAG = 45;

    /** A frame older than this doesn't count (the camera stopped sending, or the tags left the view). */
    public static long MAX_FRAME_AGE_MS = 100;

    /**
     * {@link #waitForTag} only counts the tag as seen after this many loops in a row with it in view,
     * so one stray frame can't trigger a shot.
     */
    public static int TAG_CONFIRM_LOOPS = 3;

    /** "Locked on" (for the TeleOp LEDs): the cluster center is within this many degrees of the aim point. */
    public static double LOCK_TOLERANCE_DEG = 5;
    /** Keep reporting a tag as seen this long after it drops out, so one missed frame doesn't flicker the LEDs. */
    public static long TAG_LOST_HOLD_MS = 250;

    /**
     * How long the "fireIfTag" marker watches for a tag before giving up. Put the marker at the
     * start of a Turtle Tracer wait at least this long, so the robot stays put while it watches.
     */
    public static long FIRE_IF_TAG_WAIT_MS = 5000;

    /** What the camera sees, for the TeleOp LEDs. */
    public enum TagStatus { NO_CAMERA, NONE, SEEN, LOCKED }

    /** The alliance's cluster in one frame: which tags, and where its center is. */
    public static class Target {
        public final List<Integer> ids = new ArrayList<>();
        public double xDegrees;
        public double areaPercent;
    }

    private final LimelightCamera camera;
    private Alliance alliance;
    private Target lastTarget = null;
    private int loopsInView = 0;
    private String waitStatus = null;
    private boolean lastWaitSawTag = false;
    private final ElapsedTime sinceSeen = new ElapsedTime();
    private boolean everSeen = false;

    public VisionSubsystem(HardwareMap hardwareMap, Alliance alliance) {
        this.alliance = alliance;
        camera = hardwareMap.tryGet(Limelight3A.class, LimelightCamera.LIMELIGHT) != null
                ? new LimelightCamera(hardwareMap)
                : null;
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public boolean hasCamera() {
        return camera != null;
    }

    private boolean isAllianceTag(int id) {
        return alliance == Alliance.RED
                ? id >= RED_FIRST_TAG && id <= RED_LAST_TAG
                : id >= BLUE_FIRST_TAG && id <= BLUE_LAST_TAG;
    }

    /** The alliance's cluster in the newest frame (the bigger one if two are in view), or null. */
    public Target target() {
        if (camera == null) return null;
        long age = camera.staleness();
        if (age < 0 || age > MAX_FRAME_AGE_MS) return null;

        // Group the alliance's tags by CELL (4 tags per cell).
        java.util.Map<Integer, Target> byCell = new java.util.HashMap<>();
        for (LimelightCamera.TagReading tag : camera.visibleTags()) {
            if (!isAllianceTag(tag.id)) continue;
            Target t = byCell.get(tag.id / 4);
            if (t == null) {
                t = new Target();
                byCell.put(tag.id / 4, t);
            }
            t.ids.add(tag.id);
            t.xDegrees += tag.xDegrees;
            t.areaPercent += tag.areaPercent;
        }
        Target best = null;
        for (Target t : byCell.values()) {
            t.xDegrees /= t.ids.size(); // halfway between the tags in view
            if (best == null || t.areaPercent > best.areaPercent) best = t;
        }
        return best;
    }

    /**
     * How far the center of the alliance's tag cluster is from the crosshair, left/right, in degrees.
     * Positive = to the right. NaN when none of the alliance's tags are in view.
     */
    public double targetXDegrees() {
        Target t = target();
        return t == null ? Double.NaN : t.xDegrees;
    }

    /**
     * NONE: none of the alliance's tags in view. SEEN: in view. LOCKED: in view and within
     * LOCK_TOLERANCE_DEG of the aim point (DriveSubsystem.AIM_OFFSET_DEG), so a shot now is lined up.
     */
    public TagStatus tagStatus() {
        if (camera == null) return TagStatus.NO_CAMERA;
        if (lastTarget != null) {
            return Math.abs(lastTarget.xDegrees - DriveSubsystem.AIM_OFFSET_DEG) <= LOCK_TOLERANCE_DEG
                    ? TagStatus.LOCKED : TagStatus.SEEN;
        }
        return everSeen && sinceSeen.milliseconds() < TAG_LOST_HOLD_MS ? TagStatus.SEEN : TagStatus.NONE;
    }

    /** True once the alliance's tags have been in view for TAG_CONFIRM_LOOPS loops in a row. */
    public boolean tagConfirmed() {
        return loopsInView >= TAG_CONFIRM_LOOPS;
    }

    /**
     * For Autos: wait until one of this alliance's HIVE tags is in view (a CELL has tipped toward the
     * robot), then run {@code ifSeen}. If no tag shows up within {@code timeoutMs}, run
     * {@code ifTimedOut} instead. Exactly one of the two runs, and this command ends when it does.
     *
     * <pre>
     * robot.vision.waitForTag(5000,
     *         robot.shooter.fire(),                                   // partner tipped it: shoot from here
     *         sequential(robot.drive.follow(toHive), robot.shooter.fire()))  // they missed: go do it
     * </pre>
     *
     * The tag must stay in view for TAG_CONFIRM_LOOPS loops to count. With no Limelight configured,
     * it always times out.
     */
    public Command waitForTag(double timeoutMs, Command ifSeen, Command ifTimedOut) {
        boolean[] seen = {false};
        return sequential(
                instant(() -> {
                    seen[0] = false;
                    lastWaitSawTag = false;
                    waitStatus = "waiting for a tag";
                }),
                race(
                        waitUntil(() -> seen[0] = tagConfirmed()),
                        waitMs(timeoutMs)),
                instant(() -> {
                    lastWaitSawTag = seen[0];
                    waitStatus = seen[0] ? "tag seen, running the tag action" : "timed out, running the backup";
                }),
                conditional(() -> seen[0], ifSeen, ifTimedOut));
    }

    /** Whether the last {@link #waitForTag} (or "fireIfTag" marker) saw a tag. False until one finishes. */
    public boolean lastWaitSawTag() {
        return lastWaitSawTag;
    }

    // Started at INIT so the driver can check the tags are seen before the match.
    @Override
    public void init() {
        if (camera != null) camera.start();
    }

    @Override
    public void periodic() {
        lastTarget = target();
        loopsInView = lastTarget == null ? 0 : loopsInView + 1;
        if (lastTarget != null) {
            sinceSeen.reset();
            everSeen = true;
        }
    }

    @Override
    public void stop() {
        if (camera != null) camera.stop();
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        if (camera == null) {
            telemetry.addData("Tags", "no Limelight in the configuration");
            return;
        }
        if (lastTarget == null) {
            telemetry.addData("Tags", "%s: none in view", alliance);
        } else {
            telemetry.addData("Tags", "%s: %s in view, center x %.1f°", alliance, lastTarget.ids, lastTarget.xDegrees);
        }
        if (waitStatus != null) telemetry.addData("Tag wait", waitStatus);
    }
}
