package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.GamepadControls;

/**
 * Driver controls (gamepad 1)
 *
 *   Left stick          drive / strafe
 *   Right stick X       turn
 *   Left trigger        intake (harder press = faster)
 *   Left bumper         drop / raise the flower extraction bar
 *   Right trigger       fire the catapult (one shot per pull)
 *   Options             reset heading (field-centric only)
 *
 * Subclasses pick the alliance, which sets the LED color.
 */
public abstract class MainTeleOp extends LinearOpMode {
    /** How far the right trigger must be pulled to count as a press. */
    public static double FIRE_TRIGGER_THRESHOLD = 0.5;

    protected abstract Alliance alliance();

    @Override
    public void runOpMode() {
        Scheduler.reset();
        Robot robot = new Robot(hardwareMap, telemetry, alliance(), Robot.lastPose);

        // Every driver control, in one place.
        GamepadControls controls = new GamepadControls()
                // Left stick: drive / strafe. Right stick X: turn.
                .whileActive(robot.drive.teleopDrive(
                        () -> -gamepad1.left_stick_y,
                        () -> -gamepad1.left_stick_x,
                        () -> -gamepad1.right_stick_x))
                // Left trigger: intake. Roller power = how far the trigger is pressed.
                .whileActive(robot.intake.triggerControl(() -> gamepad1.left_trigger))
                // Left bumper: drop / raise the flower extraction bar.
                .onPress(() -> gamepad1.left_bumper, robot.intake::toggleExtractor)
                // Right trigger: fire the catapult, one shot per pull.
                .onPress(() -> gamepad1.right_trigger > FIRE_TRIGGER_THRESHOLD, robot.shooter::fire)
                // Options: reset heading (field-centric only).
                .onPress(() -> gamepad1.options, robot.drive::resetHeading);

        telemetry.addLine("Ready. Push the catapult arm DOWN before START (encoders zero at START).");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        robot.start();
        controls.schedule();

        try {
            while (opModeIsActive()) {
                robot.clearBulkCache();
                Scheduler.execute();
                robot.periodic();
                robot.telemetry();
            }
        } finally {
            Scheduler.reset();
            robot.stop();
        }
    }
}
