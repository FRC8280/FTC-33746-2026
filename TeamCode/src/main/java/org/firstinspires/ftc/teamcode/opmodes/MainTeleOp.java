package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.GamepadControls;

/* Mechanical Huskies FTC 33746 (2026) */
/**
 * Driver controls (gamepad 1)
 *
 *   Left stick          drive / strafe
 *   Right stick X       turn
 *   Left trigger        intake (harder press = faster)
 *   Left bumper         bar up: drop it to DOWN.  Bar down or at FILTER: retract it
 *   A                   bar to FILTER (pollen only).  Bar at FILTER: retract it
 *   Right trigger       fire the catapult (one shot per pull)
 *   Options             set field-centric "forward" to where the robot faces (field-centric only)
 *   Share               re-home the catapult
 *
 * Subclasses pick the alliance, which sets the LED color.
 */
@Configurable
public abstract class MainTeleOp extends LinearOpMode {
    /** Right trigger counts as pulled above this... */
    public static double FIRE_TRIGGER_PRESS = 0.5;
    /** ...and as released only below this, so a half-held trigger doesn't fire twice. */
    public static double FIRE_TRIGGER_RELEASE = 0.2;

    protected abstract Alliance alliance();

    @Override
    public void runOpMode() {
        Scheduler.reset();
        Robot robot = new Robot(hardwareMap, telemetry, alliance(), Robot.autoEndPose());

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
                // A: bar to FILTER (picks up pollen, lets nectar pass). A again or left bumper retracts it.
                .onPress(() -> gamepad1.a, robot.intake::toggleFilter)
                // Right trigger: fire the catapult, one shot per pull.
                .onPress(GamepadControls.trigger(() -> gamepad1.right_trigger, FIRE_TRIGGER_PRESS, FIRE_TRIGGER_RELEASE),
                        robot.shooter::fire)
                // Options: set "driver forward" to where the robot faces now (field-centric only).
                .onPress(() -> DriveSubsystem.FIELD_CENTRIC && gamepad1.options, robot.drive::setDriverForward)
                // Share: re-home the catapult (drives the arm down to its stop and re-zeros).
                .onPress(() -> gamepad1.share, robot.shooter::home);

        telemetry.addLine("Ready. The catapult homes itself at START.");
        telemetry.update();
        waitForStart();

        if (isStopRequested()) return;

        Robot.clearAutoEndPose();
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
