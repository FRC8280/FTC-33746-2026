package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.State;
import org.firstinspires.ftc.teamcode.util.GamepadControls;

import java.util.function.BooleanSupplier;

/**
 * Step 2d: catapult encoders, homing, and shots. Keep hands clear before Share or the trigger.
 *
 * At START the motors are OFF and coasting, so the arm swings freely by hand.
 *
 *   Y                  zero the encoders here (hold the arm all the way down first)
 *   Right stick up/dn  jog the arm at up to JOG_POWER (up = launch). Cancels a running shot
 *   X                  release: motors off and coasting again
 *   Share              home: drive down to the stop and zero (watch the amps)
 *   Right trigger      fire one shot (only after zeroing or homing)
 *
 * What to check and tune, in order:
 *   1. Both encoders count UP when the arm moves up. If one counts down, its motor direction
 *      is wrong in ShooterSubsystem. If they differ a lot, the encoders aren't geared the same.
 *   2. Zero at the bottom (Y), move the arm by hand: read the ticks where it should slow
 *      down (SLOWDOWN_TICKS), where the throw should end (LAUNCH_TICKS), and HOME_TICKS near the bottom.
 *   3. Share: "amps while moving" vs "amps on the stop". Set HOME_CURRENT_AMPS between them.
 *   4. Fire. "Highest point" shows how far the arm went, "last stage" why each stage ended.
 */
@Configurable
@TeleOp(name = "2d. Shooter Test", group = "Test")
public class ShooterTest extends LinearOpMode {
    public static double JOG_POWER = 0.3;
    private static final double STICK_DEADBAND = 0.05;

    @Override
    public void runOpMode() {
        Scheduler.reset();
        ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);

        ElapsedTime sinceHomeStart = new ElapsedTime();
        double movingAmps = 0, stopAmps = 0, highestPoint = 0;
        Command running = null;
        boolean jogging = false;

        BooleanSupplier fireButton = GamepadControls.trigger(() -> gamepad1.right_trigger, 0.5, 0.2);
        boolean lastFire = false, lastShare = false, lastY = false;

        telemetry.addLine("START turns the motors OFF so the arm swings freely. Nothing moves on its own.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        shooter.setBraking(false);
        shooter.testPower(0);

        try {
            while (opModeIsActive()) {
                boolean fire = fireButton.getAsBoolean();
                double stick = -gamepad1.right_stick_y;

                if (gamepad1.y && !lastY) {
                    shooter.zeroEncoders();
                }
                if (gamepad1.x) {
                    running = cancel(running);
                    jogging = false;
                    shooter.testPower(0);
                    shooter.setBraking(false);
                }
                if (Math.abs(stick) > STICK_DEADBAND) {
                    running = cancel(running);
                    jogging = true;
                    shooter.setBraking(true);
                    shooter.testPower(stick * JOG_POWER);
                } else if (jogging) {
                    jogging = false;
                    shooter.testPower(0);
                }
                if (gamepad1.share && !lastShare) {
                    running = start(shooter, shooter.home());
                    sinceHomeStart.reset();
                    movingAmps = 0;
                    stopAmps = 0;
                }
                if (fire && !lastFire && shooter.isReady()) {
                    running = start(shooter, shooter.fire());
                    highestPoint = 0;
                }
                lastY = gamepad1.y;
                lastShare = gamepad1.share;
                lastFire = fire;

                Scheduler.execute();

                // Current is read every loop here (robot code only reads it while homing).
                double amps = shooter.currentAmps();
                if (shooter.state() == State.HOMING && sinceHomeStart.milliseconds() > ShooterSubsystem.STALL_GRACE_MS) {
                    if (shooter.speed() > ShooterSubsystem.STALL_VELOCITY) {
                        movingAmps = Math.max(movingAmps, amps);
                    } else {
                        stopAmps = Math.max(stopAmps, amps);
                    }
                }
                if (shooter.state() == State.LAUNCHING || shooter.state() == State.RETRACTING) {
                    highestPoint = Math.max(highestPoint, shooter.position());
                }

                shooter.telemetry(telemetry);
                telemetry.addData("Arm position", "%.0f ticks (%.0f°)  speed %.0f t/s",
                        shooter.position(), ShooterSubsystem.armDegrees(shooter.position()), shooter.speed());
                telemetry.addData("Amps now", "%.2f", amps);
                telemetry.addData("Last home", "amps while moving %.2f, amps on the stop %.2f  (HOME_CURRENT_AMPS = %.2f)",
                        movingAmps, stopAmps, ShooterSubsystem.HOME_CURRENT_AMPS);
                telemetry.addData("Last shot", "highest point %.0f ticks  (LAUNCH_TICKS = %d)",
                        highestPoint, ShooterSubsystem.LAUNCH_TICKS);
                telemetry.update();
            }
        } finally {
            Scheduler.reset();
            shooter.stop();
        }
    }

    private Command start(ShooterSubsystem shooter, Command command) {
        shooter.setBraking(true);
        command.schedule();
        return command;
    }

    /** Cancel properly (not Scheduler.reset) so the stage's end runs and the shooter state resets. */
    private Command cancel(Command running) {
        if (running != null && running.isScheduled()) {
            running.cancel();
        }
        return null;
    }
}
