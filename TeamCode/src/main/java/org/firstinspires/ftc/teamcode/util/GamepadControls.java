package org.firstinspires.ftc.teamcode.util;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * One place to define every driver control. Ivy has no gamepad triggers, so this
 * covers the two kinds a TeleOp needs:
 *
 * <ul>
 *   <li>{@link #whileActive}: a command that runs every loop for the whole match,
 *       for sticks and analog triggers (drive, intake).</li>
 *   <li>{@link #onPress}: schedule a command on the frame a button goes from released
 *       to pressed (fire, toggle the bar).</li>
 * </ul>
 *
 * <pre>
 * GamepadControls controls = new GamepadControls()
 *         .whileActive(robot.intake.triggerControl(() -> gamepad1.left_trigger))
 *         .onPress(() -> gamepad1.left_bumper, robot.intake::toggleExtractor);
 * controls.schedule(); // after START
 * </pre>
 *
 * The onPress factory is called on every press, so each press gets a fresh command
 * (that matters for commands with timers, like the catapult shot).
 */
public class GamepadControls {
    private static class Binding {
        final BooleanSupplier button;
        final Supplier<Command> command;
        boolean wasPressed = false;

        Binding(BooleanSupplier button, Supplier<Command> command) {
            this.button = button;
            this.command = command;
        }
    }

    private final List<Command> continuous = new ArrayList<>();
    private final List<Binding> bindings = new ArrayList<>();

    /** A command that runs for the whole TeleOp, reading its stick or trigger every loop. */
    public GamepadControls whileActive(Command command) {
        continuous.add(command);
        return this;
    }

    public GamepadControls onPress(BooleanSupplier button, Supplier<Command> command) {
        bindings.add(new Binding(button, command));
        return this;
    }

    /** Start every control. Call once, after START. */
    public void schedule() {
        // A button already held at START is not a press: it has to be released and pressed again.
        for (Binding binding : bindings) {
            binding.wasPressed = binding.button.getAsBoolean();
        }
        for (Command command : continuous) {
            Scheduler.schedule(command);
        }
        Scheduler.schedule(infinite(this::checkButtons));
    }

    private void checkButtons() {
        for (Binding binding : bindings) {
            boolean pressed = binding.button.getAsBoolean();
            if (pressed && !binding.wasPressed) {
                Scheduler.schedule(binding.command.get());
            }
            binding.wasPressed = pressed;
        }
    }
}
