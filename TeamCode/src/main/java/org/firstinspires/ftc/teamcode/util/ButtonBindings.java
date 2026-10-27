package org.firstinspires.ftc.teamcode.util;

import static com.pedropathing.ivy.commands.Commands.infinite;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * Ivy has no gamepad triggers, so this small helper schedules a command on the
 * frame a button goes from released to pressed.
 *
 * <pre>
 * ButtonBindings bindings = new ButtonBindings()
 *         .onPress(() -> gamepad1.left_bumper, robot.intake::toggleExtractor);
 * Scheduler.schedule(bindings.command());
 * </pre>
 *
 * The command factory is called on every press, so each press gets a fresh command
 * (that matters for commands with timers, like the catapult shot).
 */
public class ButtonBindings {
    private static class Binding {
        final BooleanSupplier button;
        final Supplier<Command> command;
        boolean wasPressed = false;

        Binding(BooleanSupplier button, Supplier<Command> command) {
            this.button = button;
            this.command = command;
        }
    }

    private final List<Binding> bindings = new ArrayList<>();

    public ButtonBindings onPress(BooleanSupplier button, Supplier<Command> command) {
        bindings.add(new Binding(button, command));
        return this;
    }

    public void update() {
        for (Binding binding : bindings) {
            boolean pressed = binding.button.getAsBoolean();
            if (pressed && !binding.wasPressed) {
                Scheduler.schedule(binding.command.get());
            }
            binding.wasPressed = pressed;
        }
    }

    /** An infinite command that checks the buttons every loop. */
    public Command command() {
        return infinite(this::update);
    }
}
