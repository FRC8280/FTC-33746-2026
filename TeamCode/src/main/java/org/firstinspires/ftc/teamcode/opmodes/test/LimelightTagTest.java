package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.vision.LimelightCamera;

import java.util.List;

/**
 * Stand-alone test: shows every AprilTag the Limelight 3A sees. Nothing on the robot moves.
 * Hold a tag in front of the camera and check the ID and angles on the Driver Station.
 */
@TeleOp(name = "5. Limelight Tag Test", group = "Test")
public class LimelightTagTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        LimelightCamera camera = new LimelightCamera(hardwareMap);
        camera.start();

        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("Limelight started. Press START to read tags.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            LLStatus status = camera.status();
            telemetry.addData("Limelight", "%s  temp %.1fC  %d fps  pipeline %d",
                    status.getName(), status.getTemp(), (int) status.getFps(), status.getPipelineIndex());
            telemetry.addData("Frame age (ms)", camera.staleness());

            List<LimelightCamera.TagReading> tags = camera.visibleTags();
            telemetry.addData("Tags in view", tags.size());
            for (LimelightCamera.TagReading tag : tags) {
                telemetry.addData("Tag " + tag.id, "%s  x %.1f°  y %.1f°  area %.2f%%",
                        tag.family, tag.xDegrees, tag.yDegrees, tag.areaPercent);
            }
            telemetry.update();
        }

        camera.stop();
    }
}
