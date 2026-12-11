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
 * Tags are numbered in fours from the alliance's first tag, so a tag's cluster (CELL) is
 * (id - first tag) / 4.
 *
 * The aim target is the center of one cluster: the plain average left/right angle of the
 * alliance's tags in view from the same CELL, using only the AIM_MAX_TAGS biggest (closest) ones,
 * so a third tag at the edge of the view doesn't pull the aim point. With a side-by-side pair in
 * view, that's halfway between them; with a single tag, it's that tag. The tags face down, so from the floor the cluster you see is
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
     * How long the "fireIfTag" marker watches for a tag before it shoots anyway. Put the marker at
     * the start of a Turtle Tracer wait about 1000 ms longer than this, so the robot stays put until
     * the shot is out.
     */
    public static long FIRE_IF_TAG_WAIT_MS = 15000;

    // ---- After the tag shows, wait for the CELL to finish tipping (fireOnTip and "fireIfTag").
    // The tags come into view as soon as the CELL starts to tip, so the shot waits for them to stop moving.
    /** The tags count as still while their center stays within this many degrees... */
    public static double TAG_STILL_DEG = 0.5;
    /** ...for this long. */
    public static long TAG_STILL_MS = 250;
    /** Shoot anyway this long after the tag was confirmed, even if the tags never settle. */
    public static long TAG_STILL_TIMEOUT_MS = 15000;

    /**
     * Aim at the center of at most this many tags per cluster: the biggest in the image, which are
     * the raised pair. Any extra tags in view are ignored.
     */
    public static int AIM_MAX_TAGS = 2;

    /** What the camera sees, for the TeleOp LEDs. */
    public enum TagStatus { NO_CAMERA, NONE, SEEN, LOCKED }

    /** The alliance's cluster in one frame: which tags, and where its center is. */
    public static class Target {
        public final List<Integer> ids = new ArrayList<>();
        /** Alliance tags from this cluster in view but left out of the aim point (beyond AIM_MAX_TAGS). */
        public final List<Integer> ignoredIds = new ArrayList<>();
        public double xDegrees;
        public double yDegrees;
        public double areaPercent;
    }

    private final LimelightCamera camera;
    private Alliance alliance;
    private Target lastTarget = null;
    private int loopsInView = 0;
    private String waitStatus = null;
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

    private int firstTag() {
        return alliance == Alliance.RED ? RED_FIRST_TAG : BLUE_FIRST_TAG;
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

        // Group the alliance's tags by CELL (4 tags per cell, numbered from the first tag).
        java.util.Map<Integer, List<LimelightCamera.TagReading>> byCell = new java.util.HashMap<>();
        for (LimelightCamera.TagReading tag : camera.visibleTags()) {
            if (!isAllianceTag(tag.id)) continue;
            int cell = (tag.id - firstTag()) / 4;
            List<LimelightCamera.TagReading> tags = byCell.get(cell);
            if (tags == null) {
                tags = new ArrayList<>();
                byCell.put(cell, tags);
            }
            tags.add(tag);
        }
        Target best = null;
        for (List<LimelightCamera.TagReading> tags : byCell.values()) {
            // Biggest first: keep the raised pair, drop any extra tag in view.
            java.util.Collections.sort(tags, (x, y) -> Double.compare(y.areaPercent, x.areaPercent));
            Target t = new Target();
            for (LimelightCamera.TagReading tag : tags) {
                if (t.ids.size() < Math.max(1, AIM_MAX_TAGS)) {
                    t.ids.add(tag.id);
                    t.xDegrees += tag.xDegrees;
                    t.yDegrees += tag.yDegrees;
                    t.areaPercent += tag.areaPercent;
                } else {
                    t.ignoredIds.add(tag.id);
                }
            }
            t.xDegrees /= t.ids.size(); // halfway between the tags used
            t.yDegrees /= t.ids.size();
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
                    waitStatus = "waiting for a tag";
                }),
                race(
                        waitUntil(() -> seen[0] = tagConfirmed()),
                        waitMs(timeoutMs)),
                instant(() -> waitStatus = seen[0] ? "tag seen, running the tag action" : "timed out, running the backup"),
                conditional(() -> seen[0], ifSeen, ifTimedOut));
    }

    /**
     * For Autos, after {@link #waitForTag}: ends once the tag cluster's center has stayed within
     * TAG_STILL_DEG of one spot for TAG_STILL_MS (the CELL has finished tipping), or after
     * TAG_STILL_TIMEOUT_MS. If the tags drop out of view, the still timer starts over.
     */
    public Command waitForTagStill() {
        ElapsedTime total = new ElapsedTime();
        ElapsedTime still = new ElapsedTime();
        double[] anchor = {Double.NaN, Double.NaN};
        return Command.build()
                .setStart(() -> {
                    total.reset();
                    still.reset();
                    anchor[0] = Double.NaN;
                    waitStatus = "tag seen, waiting for it to stop moving";
                })
                .setDone(() -> {
                    Target t = lastTarget;
                    if (t == null) {
                        anchor[0] = Double.NaN; // out of view: not still
                    } else if (Double.isNaN(anchor[0])
                            || Math.hypot(t.xDegrees - anchor[0], t.yDegrees - anchor[1]) > TAG_STILL_DEG) {
                        anchor[0] = t.xDegrees; // moved: start timing from here
                        anchor[1] = t.yDegrees;
                        still.reset();
                    }
                    if (!Double.isNaN(anchor[0]) && still.milliseconds() >= TAG_STILL_MS) {
                        waitStatus = String.format("tag still after %.0f ms, shooting", total.milliseconds());
                        return true;
                    }
                    if (total.milliseconds() >= TAG_STILL_TIMEOUT_MS) {
                        waitStatus = "tag never settled, shooting at the timeout";
                        return true;
                    }
                    return false;
                });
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
            telemetry.addData("Tags", "%s: aiming at %s, center x %.1f°%s", alliance, lastTarget.ids, lastTarget.xDegrees,
                    lastTarget.ignoredIds.isEmpty() ? "" : "  (ignoring " + lastTarget.ignoredIds + ")");
        }
        if (waitStatus != null) telemetry.addData("Tag wait", waitStatus);
    }
}
