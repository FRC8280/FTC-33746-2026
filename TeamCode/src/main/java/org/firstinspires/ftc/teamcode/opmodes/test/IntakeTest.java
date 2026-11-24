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
 *   Left bumper / A        toggle the bar to DOWN / FILTER and back (TeleOp holds instead; a toggle
 *                          leaves the bar in place while you nudge it)
 *
 * Finding the three bar positions for each servo (no redeploy needed):
 *   Right bumper           pick which servo the dpad moves: BOTH, LEFT, RIGHT
 *   Dpad up / down         nudge by 0.01
 *   Dpad right / left      nudge by 0.05
 *   X / Y / B              save where each servo is now as its UP / DOWN / FILTER for the rest of this run
 *
 * Get close with BOTH, then pick LEFT and RIGHT to even them out so the bar sits level. Start at
 * UP and nudge in small steps so the bar can't hit anything. When the positions are right, copy
 * the six numbers from telemetry into IntakeSubsystem (or set them in Panels).
 */
@TeleOp(name = "2b. Intake Test", group = "Test")
public class IntakeTest extends LinearOpMode {
    private enum Target { BOTH, LEFT, RIGHT }

    private Target target = Target.BOTH;

    @Override
    public void runOpMode() {
        Scheduler.reset();
        IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);

        GamepadControls controls = new GamepadControls()
                .whileActive(infinite(() -> intake.setRollerPower(gamepad1.left_trigger - gamepad1.right_trigger))
                        .requiring(intake.roller))
                .onPress(() -> gamepad1.left_bumper, intake::toggleExtractor)
                .onPress(() -> gamepad1.a, intake::toggleFilter)
                .onPress(() -> gamepad1.right_bumper, () -> instant(
                        () -> target = Target.values()[(target.ordinal() + 1) % Target.values().length]))
                .onPress(() -> gamepad1.dpad_up, () -> nudge(intake, 0.01))
                .onPress(() -> gamepad1.dpad_down, () -> nudge(intake, -0.01))
                .onPress(() -> gamepad1.dpad_right, () -> nudge(intake, 0.05))
                .onPress(() -> gamepad1.dpad_left, () -> nudge(intake, -0.05))
                .onPress(() -> gamepad1.x, () -> instant(() -> {
                    IntakeSubsystem.LEFT_UP = intake.leftServoPosition();
                    IntakeSubsystem.RIGHT_UP = intake.rightServoPosition();
                }))
                .onPress(() -> gamepad1.y, () -> instant(() -> {
                    IntakeSubsystem.LEFT_DOWN = intake.leftServoPosition();
                    IntakeSubsystem.RIGHT_DOWN = intake.rightServoPosition();
                }))
                .onPress(() -> gamepad1.b, () -> instant(() -> {
                    IntakeSubsystem.LEFT_FILTER = intake.leftServoPosition();
                    IntakeSubsystem.RIGHT_FILTER = intake.rightServoPosition();
                }));

        telemetry.addLine(String.format("START moves the bar to UP (L %.2f  R %.2f).",
                IntakeSubsystem.LEFT_UP, IntakeSubsystem.RIGHT_UP));
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        intake.init(); // bar to UP
        controls.schedule();

        try {
            while (opModeIsActive()) {
                Scheduler.execute();
                intake.telemetry(telemetry);
                telemetry.addData("Dpad moves", "%s   (right bumper changes)", target);
                telemetry.addData("Servos now", "L %.2f   R %.2f",
                        intake.leftServoPosition(), intake.rightServoPosition());
                telemetry.addLine();
                telemetry.addLine("Copy into IntakeSubsystem when right:");
                telemetry.addData("LEFT_UP / RIGHT_UP", "%.2f / %.2f",
                        IntakeSubsystem.LEFT_UP, IntakeSubsystem.RIGHT_UP);
                telemetry.addData("LEFT_DOWN / RIGHT_DOWN", "%.2f / %.2f",
                        IntakeSubsystem.LEFT_DOWN, IntakeSubsystem.RIGHT_DOWN);
                telemetry.addData("LEFT_FILTER / RIGHT_FILTER", "%.2f / %.2f",
                        IntakeSubsystem.LEFT_FILTER, IntakeSubsystem.RIGHT_FILTER);
                telemetry.update();
            }
        } finally {
            Scheduler.reset();
            intake.stop();
        }
    }

    private Command nudge(IntakeSubsystem intake, double amount) {
        return instant(() -> {
            double left = intake.leftServoPosition();
            double right = intake.rightServoPosition();
            if (target != Target.RIGHT) left = Range.clip(left + amount, 0, 1);
            if (target != Target.LEFT) right = Range.clip(right + amount, 0, 1);
            intake.setExtractorServos(left, right);
        }).requiring(intake.extractor);
    }
}
