package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.vision.LimelightCamera;

/**
 * The Limelight 3A, filtered to the AprilTag for the alliance the robot is really on.
 *
 * Only that tag counts. Tags for the other alliance (and any other tag) are ignored, so the aim
 * can't lock onto the wrong goal. The alliance comes from the TeleOp / Auto init buttons
 * (X red, Y blue) through {@link org.firstinspires.ftc.teamcode.Robot#setAlliance}.
 *
 * If no Limelight is in the Robot Configuration, this does nothing and reports no tag, so the
 * rest of the robot still runs.
 */
@Configurable
public class VisionSubsystem implements Subsystem {
    /**
     * The AprilTag ID to aim at for each alliance. -1 means "not set yet": then the biggest tag
     * in view is used, whatever its ID, and telemetry warns about it.
     */
    public static int BLUE_TAG_ID = -1;
    public static int RED_TAG_ID = -1;

    /** A frame older than this doesn't count (the camera stopped sending, or the tag left the view). */
    public static long MAX_FRAME_AGE_MS = 100;

    private final LimelightCamera camera;
    private Alliance alliance;
    private LimelightCamera.TagReading lastTag = null;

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

    /** The tag ID for the current alliance, or -1 if it hasn't been set. */
    public int targetTagId() {
        return alliance == Alliance.RED ? RED_TAG_ID : BLUE_TAG_ID;
    }

    /** The alliance's tag in the newest frame, or null if it isn't in view. */
    public LimelightCamera.TagReading targetTag() {
        if (camera == null) return null;
        long age = camera.staleness();
        if (age < 0 || age > MAX_FRAME_AGE_MS) return null;

        int wanted = targetTagId();
        LimelightCamera.TagReading best = null;
        for (LimelightCamera.TagReading tag : camera.visibleTags()) {
            if (wanted >= 0 ? tag.id == wanted : best == null || tag.areaPercent > best.areaPercent) {
                best = tag;
            }
        }
        return best;
    }

    /**
     * How far the alliance's tag is from the crosshair, left/right, in degrees. Positive = the tag
     * is to the right. NaN when the tag isn't in view.
     */
    public double targetXDegrees() {
        LimelightCamera.TagReading tag = targetTag();
        return tag == null ? Double.NaN : tag.xDegrees;
    }

    // Started at INIT so the driver can check the tag is seen before the match.
    @Override
    public void init() {
        if (camera != null) camera.start();
    }

    @Override
    public void periodic() {
        lastTag = targetTag();
    }

    @Override
    public void stop() {
        if (camera != null) camera.stop();
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        if (camera == null) {
            telemetry.addData("Tag", "no Limelight in the configuration");
            return;
        }
        int id = targetTagId();
        String which = id >= 0 ? "tag " + id : "ANY tag (set " + alliance + "_TAG_ID)";
        if (lastTag == null) {
            telemetry.addData("Tag", "%s %s: not in view", alliance, which);
        } else {
            telemetry.addData("Tag", "%s %s: seen tag %d, x %.1f°", alliance, which, lastTag.id, lastTag.xDegrees);
        }
    }
}
