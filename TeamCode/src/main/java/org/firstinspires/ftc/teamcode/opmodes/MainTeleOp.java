package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LedSubsystem;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.GamepadControls;

/* Mechanical Huskies FTC 33746 (2026) */
/**
 * Driver controls (gamepad 1)
 *
 * Before START:
 *   X                   alliance = red
 *   Y                   alliance = blue
 *   A                   use / ignore the heading the Auto recorded
 *
 * After START:
 *   Left stick          drive / strafe
 *   Right stick X       turn
 *   Left trigger        intake at a set speed (hold)
 *   Left bumper         hold: bar DOWN and intake runs.  Release: bar UP, intake stops.
 *   Right bumper        intake in reverse (hold; wins over the left trigger and left bumper)
 *   X (Square)          turn to face this alliance's AprilTag (PID). Left stick still drives.
 *                       Right stick past 20% cancels it
 *   Right trigger       fire with 4 balls loaded (one shot per pull)
 *   Y / B / A           fire with 3 / 2 / 1 balls loaded (less power)
 *   Options             set field-centric "forward" to where the robot faces (field-centric only)
 *   Share               re-home the catapult
 *   Dpad down           hold: shake pollen loose (the bar rocks and the robot rocks forward / back;
 *                       the sticks do nothing while it's held)
 *
 * LEDs: yellow = no tag, green = tag in view, blinking green = locked on (within 5°).
 * Orange blink = catapult busy or not homed (wins over the tag colors).
 *
 * The controller rumbles once with PARK_WARNING_SEC (15 s) left in the driver period: time to park.
 *
 * The alliance and heading come from the last Auto. The alliance sets the LED color and the AprilTag to aim at; X / Y change it
 * without touching the heading. With a recorded heading, field-centric uses the driver direction below
 * for the side the Auto's paths are drawn for (the pose is in that side's coordinates, even when the
 * same paths ran from the other side). With none, the robot must face away from the driver at START.
 */
@Configurable
@TeleOp(name = "TeleOp", group = "Competition")
public class MainTeleOp extends LinearOpMode {
    /** Right trigger counts as pulled above this... */
    public static double FIRE_TRIGGER_PRESS = 0.5;
    /** ...and as released only below this, so a half-held trigger doesn't fire twice. */
    public static double FIRE_TRIGGER_RELEASE = 0.2;

    /** Length of the driver-controlled period, timed from START. */
    public static double TELEOP_LENGTH_SEC = 120;
    /** Rumble the controller when this much time is left, as the signal to go park. */
    public static double PARK_WARNING_SEC = 15;
    public static int PARK_RUMBLE_MS = 1000;

    /**
     * The Pedro field heading that points straight away from each alliance's driver, in the coordinates
     * of paths drawn for that side. Red drivers stand at the x = 0 edge and look toward +x; blue drivers
     * stand at x = 144 and look toward -x.
     */
    public static double BLUE_DRIVER_FORWARD_DEG = 180;
    public static double RED_DRIVER_FORWARD_DEG = 0;

    @Override
    public void runOpMode() {
        Scheduler.reset();

        Alliance recordedAlliance = Robot.autoEndAlliance();
        Alliance pathSide = Robot.autoEndPathSide();
        boolean hasRecording = recordedAlliance != null && pathSide != null;
        Alliance alliance = hasRecording ? recordedAlliance : Alliance.BLUE;
        String allianceSource = hasRecording ? "from Auto" : "default, press X or Y";
        boolean useRecordedHeading = hasRecording;

        Robot robot = new Robot(hardwareMap, telemetry, alliance, Robot.autoEndPose());
        robot.init(); // extraction bar to UP

        // Every driver control after START, in one place. The buttons before START are in the init loop below.
        GamepadControls controls = new GamepadControls()
                // Left stick: drive / strafe. Right stick X: turn.
                .whileActive(robot.drive.teleopDrive(
                        () -> -gamepad1.left_stick_y,
                        () -> -gamepad1.left_stick_x,
                        () -> -gamepad1.right_stick_x))
                // Both intakes are on the left: left trigger = intake at a set speed, left bumper = the
                // bar button (it runs the intake too). Right bumper: hold to run the intake in reverse.
                .whileActive(robot.intake.driverControl(() -> gamepad1.left_trigger, () -> gamepad1.right_bumper,
                        () -> gamepad1.left_bumper))
                // Left bumper: flower extraction bar DOWN while held, UP on release.
                .whileActive(robot.intake.holdControl(() -> gamepad1.left_bumper))
                // X (Square): turn to face the alliance's AprilTag. The right stick past AIM_ABORT_STICK cancels.
                .onPress(() -> gamepad1.x, () -> robot.drive.aimAtTag(robot.vision::targetXDegrees,
                        () -> Math.hypot(gamepad1.right_stick_x, gamepad1.right_stick_y) > DriveSubsystem.AIM_ABORT_STICK))
                // Fire, one shot per press. The button says how many balls are loaded, which sets the power.
                .onPress(GamepadControls.trigger(() -> gamepad1.right_trigger, FIRE_TRIGGER_PRESS, FIRE_TRIGGER_RELEASE),
                        () -> robot.shooter.fire(4))
                .onPress(() -> gamepad1.y, () -> robot.shooter.fire(3))
                .onPress(() -> gamepad1.b, () -> robot.shooter.fire(2))
                .onPress(() -> gamepad1.a, () -> robot.shooter.fire(1))
                // Options: set "driver forward" to where the robot faces now (field-centric only).
                .onPress(() -> DriveSubsystem.FIELD_CENTRIC && gamepad1.options, robot.drive::setDriverForward)
                // Share: re-home the catapult (drives the arm down to its stop and re-zeros).
                .onPress(() -> gamepad1.share, robot.shooter::home);
                // Dpad down: hold to shake pollen loose (bar servos and the robot rock a little).
                //.whileActive(robot.shakePollenWhileHeld(() -> gamepad1.dpad_down))
                ;

        boolean lastA = false;
        while (opModeInInit()) {
            robot.clearBulkCache();
            robot.drive.periodic(); // keeps the heading right if the robot gets bumped before START
            robot.vision.periodic();

            // X: red. Y: blue.
            if (gamepad1.x || gamepad1.y) {
                alliance = gamepad1.x ? Alliance.RED : Alliance.BLUE;
                allianceSource = "set by driver";
                robot.setAlliance(alliance);
            }
            // A: use / ignore the recorded heading. A toggle, so a wrong press can be undone.
            if (gamepad1.a && !lastA && hasRecording) {
                useRecordedHeading = !useRecordedHeading;
            }
            lastA = gamepad1.a;
            robot.leds.show(LedSubsystem.Pattern.ALLIANCE);

            telemetry.addData("Alliance", "%s (%s)", alliance, allianceSource);
            if (useRecordedHeading) {
                telemetry.addData("Heading", "%.1f° (from Auto, paths drawn for %s)",
                        AngleUnit.normalizeDegrees(Math.toDegrees(robot.drive.pose().heading())), pathSide);
            } else {
                telemetry.addData("Heading", "not set: face the robot away from the driver before START");
            }
            robot.vision.telemetry(telemetry);
            telemetry.addLine();
            telemetry.addLine(hasRecording ? "X = Red   Y = Blue   A = use / ignore Auto heading" : "X = Red   Y = Blue");
            telemetry.addLine("The catapult homes itself at START.");
            telemetry.update();
        }

        if (isStopRequested()) {
            robot.leds.stop();
            return;
        }

        Robot.clearAutoEnd();
        robot.start(); // driver forward starts as the way the robot faces now
        robot.showTagStatusOnLeds(true); // LEDs: yellow no tag, green tag, blinking green locked on
        if (useRecordedHeading) {
            // The path side, not the LED alliance: the pose is in the path side's coordinates.
            robot.drive.setDriverForwardHeading(Math.toRadians(
                    pathSide == Alliance.RED ? RED_DRIVER_FORWARD_DEG : BLUE_DRIVER_FORWARD_DEG));
        }
        controls.schedule();
        ElapsedTime matchTimer = new ElapsedTime();
        boolean parkWarned = false;

        try {
            while (opModeIsActive()) {
                robot.clearBulkCache();
                Scheduler.execute();
                robot.periodic();

                // Endgame: one rumble with PARK_WARNING_SEC left, so the driver knows to go park.
                double secondsLeft = TELEOP_LENGTH_SEC - matchTimer.seconds();
                if (!parkWarned && secondsLeft <= PARK_WARNING_SEC) {
                    gamepad1.rumble(1.0, 1.0, PARK_RUMBLE_MS);
                    parkWarned = true;
                }
                telemetry.addData("Time left", "%.0f s%s", Math.max(0, secondsLeft), parkWarned ? "  PARK" : "");
                robot.telemetry();
            }
        } finally {
            Scheduler.reset();
            robot.stop();
        }
    }
}
