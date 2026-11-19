package org.firstinspires.ftc.teamcode.opmodes.test;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.util.GamepadControls;

/**
 * Step 2b: intake roller and the flower extraction bar.
 *
 *   Left trigger           roller in       (check: game pieces go in, ticks count UP)
 *   Right trigger          roller out
 *   Left bumper / A        the real TeleOp bar controls (DOWN toggle / FILTER toggle)
 *
 * Finding the three bar positions (no redeploy needed):
 *   Dpad up / down         nudge the bar by 0.01
 *   Dpad right / left      nudge the bar by 0.05
 *   X / Y / B              use the current spot as UP / DOWN / FILTER for the rest of this run
 *
 * Start at the UP value and nudge in small steps so the bar can't hit anything. When the
 * positions are right, copy the numbers from telemetry into IntakeSubsystem.
 */
@TeleOp(name = "2b. Intake Test", group = "Test")
public class IntakeTest extends LinearOpMode {
    private double testPosition;

    @Override
    public void runOpMode() {
        Scheduler.reset();
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
        testPosition = IntakeSubsystem.EXTRACTOR_UP;

        GamepadControls controls = new GamepadControls()
                .whileActive(infinite(() -> intake.setRollerPower(gamepad1.left_trigger - gamepad1.right_trigger))
                        .requiring(intake.roller))
                .onPress(() -> gamepad1.left_bumper, intake::toggleExtractor)
                .onPress(() -> gamepad1.a, intake::toggleFilter)
                .onPress(() -> gamepad1.dpad_up, () -> nudge(intake, 0.01))
                .onPress(() -> gamepad1.dpad_down, () -> nudge(intake, -0.01))
                .onPress(() -> gamepad1.dpad_right, () -> nudge(intake, 0.05))
                .onPress(() -> gamepad1.dpad_left, () -> nudge(intake, -0.05))
                .onPress(() -> gamepad1.x, () -> instant(() -> IntakeSubsystem.EXTRACTOR_UP = testPosition))
                .onPress(() -> gamepad1.y, () -> instant(() -> IntakeSubsystem.EXTRACTOR_DOWN = testPosition))
                .onPress(() -> gamepad1.b, () -> instant(() -> IntakeSubsystem.EXTRACTOR_FILTER = testPosition));

        telemetry.addLine("START moves the bar to UP (" + IntakeSubsystem.EXTRACTOR_UP + ").");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        intake.init(); // bar to UP
        controls.schedule();

        try {
            while (opModeIsActive()) {
                Scheduler.execute();
                intake.telemetry(telemetry);
                telemetry.addData("Nudged bar position", "%.2f", testPosition);
                telemetry.addLine("Copy into IntakeSubsystem when right:");
                telemetry.addData("EXTRACTOR_UP", "%.2f", IntakeSubsystem.EXTRACTOR_UP);
                telemetry.addData("EXTRACTOR_DOWN", "%.2f", IntakeSubsystem.EXTRACTOR_DOWN);
                telemetry.addData("EXTRACTOR_FILTER", "%.2f", IntakeSubsystem.EXTRACTOR_FILTER);
                telemetry.update();
            }
        } finally {
            Scheduler.reset();
            intake.stop();
        }
    }

    private Command nudge(IntakeSubsystem intake, double amount) {
        return instant(() -> {
            testPosition = Range.clip(testPosition + amount, 0, 1);
            intake.setExtractorServos(testPosition);
        }).requiring(intake.extractor);
    }
}
