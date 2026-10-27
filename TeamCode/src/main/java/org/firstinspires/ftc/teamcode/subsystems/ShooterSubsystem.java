package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.turtletracerlib.pathing.NamedCommands;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Two-motor catapult, based on the Robonauts Everybot (DECODE) shooter.
 *
 * How the Everybot does it (no encoders):
 *   - Right bumper: both motors at full power to swing the arm up and throw.
 *   - Right trigger: full power the other way to bring the arm back down.
 *   - Otherwise: a small "hold" power toward DOWN so the arm doesn't bounce up while driving.
 *
 * This version uses the encoders so one button press does the whole shot:
 *   launch at full power until the arm reaches LAUNCH_TICKS, then retract until it is back
 *   under HOME_TICKS, then hold. Each stage also has a timeout so a jam can't stall the motors.
 *
 * Sign convention: positive power = launch. The Everybot used catapult1 REVERSE / catapult2
 * FORWARD with -1 to launch; the directions are flipped here so +1 launches.
 *
 * The encoders are zeroed when START is pressed, so the arm MUST be all the way down at START.
 * If it isn't down during init, push it down by hand before pressing START.
 */
public class ShooterSubsystem implements Subsystem {
    public static double LAUNCH_POWER = 1.0;
    public static double RETRACT_POWER = -1.0;
    public static double HOLD_POWER = -0.2;

    // Tune: start TeleOp with the arm down, move it by hand, and read "Catapult" ticks in telemetry.
    public static int LAUNCH_TICKS = 300;
    public static int HOME_TICKS = 20;
    public static double LAUNCH_TIMEOUT_MS = 600;
    public static double RETRACT_TIMEOUT_MS = 1200;

    public enum State { HOLDING, LAUNCHING, RETRACTING }

    private final DcMotorEx catapult1, catapult2;
    private State state = State.HOLDING;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        catapult1 = hardwareMap.get(DcMotorEx.class, "catapult1");
        catapult2 = hardwareMap.get(DcMotorEx.class, "catapult2");
        catapult1.setDirection(DcMotorSimple.Direction.FORWARD);
        catapult2.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotorEx motor : new DcMotorEx[]{catapult1, catapult2}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // Power control like the Everybot; the encoders are only read.
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /** Make the arm's current position 0. Only call this with the arm all the way down. */
    public void zeroEncoders() {
        for (DcMotorEx motor : new DcMotorEx[]{catapult1, catapult2}) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /** Arm angle in encoder ticks, averaged across both motors. 0 = down. */
    public double position() {
        return (catapult1.getCurrentPosition() + catapult2.getCurrentPosition()) / 2.0;
    }

    public State state() {
        return state;
    }

    /** True when the arm is down and a new shot can start. */
    public boolean isReady() {
        return state == State.HOLDING;
    }

    private void setPower(double power) {
        catapult1.setPower(power);
        catapult2.setPower(power);
    }

    private void hold() {
        state = State.HOLDING;
        setPower(HOLD_POWER);
    }

    // Zero at START rather than INIT, so the arm can be pushed down by hand during init.
    // Hold power also starts here so the robot doesn't move before the match.
    @Override
    public void start() {
        zeroEncoders();
        hold();
    }

    @Override
    public void stop() {
        setPower(0);
    }

    // ---------------------------------------------------------------- commands

    /**
     * Throw, return, and hold. Pressing fire again during a shot is ignored
     * (CANCEL means "if the shooter is busy, don't start this one").
     */
    public Command fire() {
        return sequential(launch(), retract())
                .setConflictBehavior(ConflictBehavior.CANCEL);
    }

    private Command launch() {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    state = State.LAUNCHING;
                    setPower(LAUNCH_POWER);
                })
                .setDone(() -> position() >= LAUNCH_TICKS || timer.milliseconds() >= LAUNCH_TIMEOUT_MS)
                .setEnd(endCondition -> hold())
                .requiring(this);
    }

    private Command retract() {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    state = State.RETRACTING;
                    setPower(RETRACT_POWER);
                })
                .setDone(() -> position() <= HOME_TICKS || timer.milliseconds() >= RETRACT_TIMEOUT_MS)
                .setEnd(endCondition -> hold())
                .requiring(this);
    }

    @Override
    public void registerNamedCommands() {
        // Named commands are plain Runnables, so this one hands the shot to the Ivy scheduler.
        NamedCommands.registerCommand("fire", () -> fire().schedule());
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Catapult", "%s  ticks %d / %d  power %.2f",
                state, catapult1.getCurrentPosition(), catapult2.getCurrentPosition(), catapult1.getPower());
    }
}
