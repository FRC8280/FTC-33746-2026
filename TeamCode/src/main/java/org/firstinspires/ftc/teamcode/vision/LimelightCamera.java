package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Limelight 3A, configured on the Robot Controller as an Ethernet device named "limelight".
 *
 * This class only reads AprilTags (ID and where they are in the image). It does NOT use botpose
 * or feed anything into odometry. That will be added later.
 *
 * The robot uses it through {@link org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem},
 * which keeps only the alliance's tag. The Limelight test OpMode uses it directly.
 */
public class LimelightCamera {
    /** Robot Configuration name */
    public static final String LIMELIGHT = "limelight";

    /** Pipeline slot that is set up for AprilTags in the Limelight web UI (http://limelight.local:5801). */
    public static int APRILTAG_PIPELINE = 0;

    /** One AprilTag seen in the latest frame. Angles are degrees from the crosshair. */
    public static class TagReading {
        public final int id;
        public final String family;
        public final double xDegrees;
        public final double yDegrees;
        public final double areaPercent;

        TagReading(LLResultTypes.FiducialResult fiducial) {
            id = fiducial.getFiducialId();
            family = fiducial.getFamily();
            xDegrees = fiducial.getTargetXDegrees();
            yDegrees = fiducial.getTargetYDegrees();
            areaPercent = fiducial.getTargetArea();
        }
    }

    private final Limelight3A limelight;

    public LimelightCamera(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT);
        limelight.setPollRateHz(100);
    }

    public void start() {
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();
    }

    public void stop() {
        limelight.stop();
    }

    public LLStatus status() {
        return limelight.getStatus();
    }

    /** Tags in the newest valid frame, or an empty list if nothing is in view. */
    public List<TagReading> visibleTags() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return Collections.emptyList();
        }
        List<TagReading> tags = new ArrayList<>();
        for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
            tags.add(new TagReading(fiducial));
        }
        return tags;
    }

    /** How old the latest frame is, in milliseconds. Large numbers mean the camera stopped sending. */
    public long staleness() {
        LLResult result = limelight.getLatestResult();
        return result == null ? -1 : result.getStaleness();
    }
}
