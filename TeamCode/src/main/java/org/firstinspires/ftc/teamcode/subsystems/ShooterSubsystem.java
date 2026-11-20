package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.turtletracerlib.pathing.NamedCommands;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Two-motor catapult, based on the Robonauts Everybot (DECODE) shooter.
 *
 * How the Everybot does it (no encoders):
 *   - Right bumper: both motors at full power to swing the arm up and throw.
 *   - Right trigger: full power the other way to bring the arm back down.
 *   - Otherwise: a small "hold" power toward DOWN so the arm doesn't bounce up while driving.
 *
 * This version uses the encoders so one trigger pull does the whole shot:
 *   1. Launch at full power until the arm reaches LAUNCH_TICKS.
 *   2. Retract fast, then slow for the last SLOWDOWN_TICKS so it doesn't slam the bottom stop.
 *   3. Hold.
 *
 * Every stage also stops if the encoders say the arm has STALLED (powered but not moving),
 * so a jam or a target set past the hard stop can't hold the motors at full power.
 *
 * Homing: at START the arm drives down slowly until it is pressing on the bottom stop
 * (motor current spikes, or the encoders stop moving), then the encoders are zeroed there.
 * No one has to push the arm down by hand. Drivers can re-home during TeleOp.
 *
 * Both encoders are read, and the arm position is whichever one reads further up.
 * If one encoder cable comes loose and reads 0, the other one still ends each stage on time;
 * telemetry warns when the two disagree.
 *
 * Sign convention: positive power = launch. The Everybot used catapult1 REVERSE / catapult2
 * FORWARD with -1 to launch; the directions are flipped here so +1 launches.
 */
@Configurable
public class ShooterSubsystem implements Subsystem {
    // Robot Configuration names
    public static final String CATAPULT_1 = "catapult1";
    public static final String CATAPULT_2 = "catapult2";

    // Motors: goBILDA 5203 Yellow Jacket, 26.9:1, 223 RPM.
    // 751.8 encoder ticks per output-shaft turn (2.09 per degree); 9.2 A stall at 12 V.
    public static final double TICKS_PER_OUTPUT_REV = 751.8;
    /** Output-shaft turns per arm turn. 1.0 = arm mounted straight on the motor shaft; change if geared. */
    public static double ARM_GEAR_RATIO = 1.0;

    public static double LAUNCH_POWER = 1.0;
    public static double RETRACT_POWER = -1.0;
    public static double RETRACT_SLOW_POWER = -0.3;
    public static double HOLD_POWER = 0;//-0.2;
    public static double HOME_POWER = -0.36;//-0.25;

    // Tune: read "Catapult" ticks in telemetry while moving the arm by hand.
    // Telemetry also shows the arm angle, using TICKS_PER_OUTPUT_REV and ARM_GEAR_RATIO.
    /** About 144° of output-shaft travel. */
    public static int LAUNCH_TICKS = 125;
    /** Below this (about 38°), retract switches to RETRACT_SLOW_POWER. */
    public static int SLOWDOWN_TICKS = 80;
    /** About 10°. */
    public static int HOME_TICKS = 16;

    /**
     * Homing is done when either motor draws at least this much. A stalled 5203 draws about
     * HOME_POWER x 9.2 A, so about 2.3 A at the default -0.25: this must be below that.
     * Tune: in the Shooter Test, set it between "amps while moving" and "amps on the stop".
     */
    public static double HOME_CURRENT_AMPS = 6;//1.5;

    /**
     * Slower than this (ticks/second) counts as "not moving". Full speed is about 2,800 t/s;
     * the arm moves at roughly 700 t/s at HOME_POWER, so 30 t/s (about 2 RPM) is clearly stopped.
     */
    public static double STALL_VELOCITY = 30;
    /** Give the motors this long to start moving before checking for a stall. */
    public static double STALL_GRACE_MS = 150;
    /** Not moving for this long = stalled. */
    public static double STALL_TIME_MS = 100;
    /** Last-resort limit for one stage. Stall detection should always end a stage first. */
    public static double STAGE_TIMEOUT_MS = 1500;
    public static double HOME_TIMEOUT_MS = 2000;

    /** Warn when the two encoders differ by more than this. */
    public static int ENCODER_MISMATCH_TICKS = 60;

    public enum State { HOMING, HOLDING, LAUNCHING, RETRACTING }

    private enum StopReason { TARGET, STALLED, TIMEOUT }

    private final DcMotorEx catapult1, catapult2;
    private State state = State.HOLDING;
    private boolean homed = false;
    private String lastResult = "none";

    public ShooterSubsystem(HardwareMap hardwareMap) {
        catapult1 = hardwareMap.get(DcMotorEx.class, CATAPULT_1);
        catapult2 = hardwareMap.get(DcMotorEx.class, CATAPULT_2);
        catapult1.setDirection(DcMotorSimple.Direction.FORWARD);
        catapult2.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotorEx motor : new DcMotorEx[]{catapult1, catapult2}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // Power control like the Everybot; the encoders are only read.
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    /** Make the arm's current position 0 and count it as homed. Only call this with the arm all the way down. */
    public void zeroEncoders() {
        for (DcMotorEx motor : new DcMotorEx[]{catapult1, catapult2}) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        homed = true;
    }

    /** For the Shooter Test only: run both motors at a raw power (positive = launch). */
    public void testPower(double power) {
        setPower(power);
    }

    /** For the Shooter Test only: false lets the arm swing freely by hand when the power is 0. */
    public void setBraking(boolean brake) {
        DcMotor.ZeroPowerBehavior behavior = brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT;
        catapult1.setZeroPowerBehavior(behavior);
        catapult2.setZeroPowerBehavior(behavior);
    }

    /** Arm angle above the bottom stop for a position in ticks. Only for display: the code works in ticks. */
    public static double armDegrees(double ticks) {
        return ticks / TICKS_PER_OUTPUT_REV / ARM_GEAR_RATIO * 360.0;
    }

    /** Arm speed in ticks/second: whichever encoder reads faster. */
    public double speed() {
        return Math.max(Math.abs(catapult1.getVelocity()), Math.abs(catapult2.getVelocity()));
    }

    /** Arm angle in encoder ticks (0 = down): whichever encoder reads further up. */
    public double position() {
        return Math.max(catapult1.getCurrentPosition(), catapult2.getCurrentPosition());
    }

    private boolean isMoving() {
        return speed() > STALL_VELOCITY;
    }

    /**
     * The higher of the two motor currents. Current isn't part of the bulk read (each call
     * is an extra hub read), so robot code only calls this while homing.
     */
    public double currentAmps() {
        return Math.max(catapult1.getCurrent(CurrentUnit.AMPS), catapult2.getCurrent(CurrentUnit.AMPS));
    }

    public State state() {
        return state;
    }

    /** True when the arm is homed, down, and a new shot can start. */
    public boolean isReady() {
        return homed && state == State.HOLDING;
    }

    private void setPower(double power) {
        catapult1.setPower(power);
        catapult2.setPower(power);
    }

    private void hold() {
        state = State.HOLDING;
        setPower(HOLD_POWER);
    }

    // Homing starts at START, not in init, so nothing moves before the match.
    @Override
    public void start() {
        home().schedule();
    }

    @Override
    public void stop() {
        setPower(0);
    }

    // ---------------------------------------------------------------- commands

    /**
     * One shot: launch, retract, hold. Does nothing if homing failed or a shot is already
     * in progress, so a second trigger pull is harmless.
     *
     * Scheduled on its own (TeleOp), it is ignored while the shooter is busy, homing included:
     * CANCEL means "if the shooter is busy, don't start this one". Used inside an auto routine,
     * it waits for homing to finish first.
     */
    public Command fire() {
        return shot().setConflictBehavior(ConflictBehavior.CANCEL);
    }

    private CommandBuilder shot() {
        return sequential(
                waitUntil(() -> state != State.HOMING),
                conditional(this::isReady,
                        sequential(launch(), retract()),
                        instant(() -> {})));
    }

    /** Drive down gently until the arm is on the bottom stop, then zero the encoders there. */
    public Command home() {
        // Current is checked only after STALL_GRACE_MS: motors draw a burst when they start.
        return stage(State.HOMING, () -> HOME_POWER, () -> currentAmps() >= HOME_CURRENT_AMPS,
                true, HOME_TIMEOUT_MS,
                (endCondition, reason) -> {
                    // A timeout means the arm never reached the stop: zeroing there would be wrong.
                    if (endCondition == EndCondition.NATURALLY && reason != StopReason.TIMEOUT) {
                        zeroEncoders();
                    }
                });
    }

    private Command launch() {
        return stage(State.LAUNCHING, () -> LAUNCH_POWER, () -> position() >= LAUNCH_TICKS,
                false, STAGE_TIMEOUT_MS, (endCondition, reason) -> {});
    }

    private Command retract() {
        return stage(State.RETRACTING,
                () -> position() <= SLOWDOWN_TICKS ? RETRACT_SLOW_POWER : RETRACT_POWER,
                () -> position() <= HOME_TICKS,
                false, STAGE_TIMEOUT_MS, (endCondition, reason) -> {});
    }

    private interface StageEnd {
        void accept(EndCondition endCondition, StopReason reason);
    }

    /**
     * Runs the motors at {@code power} until {@code reachedTarget}, a stall, or the timeout,
     * then holds. Stall = the encoders haven't moved for STALL_TIME_MS (after STALL_GRACE_MS to spin up).
     * {@code targetAfterGrace} also delays the target check by STALL_GRACE_MS.
     */
    private Command stage(State stageState, DoubleSupplier power, BooleanSupplier reachedTarget,
                          boolean targetAfterGrace, double timeoutMs, StageEnd onEnd) {
        ElapsedTime sinceStart = new ElapsedTime();
        ElapsedTime sinceMoving = new ElapsedTime();
        StopReason[] reason = new StopReason[1];
        boolean[] running = {false};

        return Command.build()
                .setStart(() -> {
                    running[0] = true;
                    sinceStart.reset();
                    sinceMoving.reset();
                    reason[0] = null;
                    state = stageState;
                    setPower(power.getAsDouble());
                })
                .setExecute(() -> {
                    setPower(power.getAsDouble());
                    if (isMoving()) sinceMoving.reset();
                })
                .setDone(() -> {
                    boolean pastGrace = sinceStart.milliseconds() >= STALL_GRACE_MS;
                    if ((pastGrace || !targetAfterGrace) && reachedTarget.getAsBoolean()) {
                        reason[0] = StopReason.TARGET;
                    } else if (pastGrace && sinceMoving.milliseconds() >= STALL_TIME_MS) {
                        reason[0] = StopReason.STALLED;
                    } else if (sinceStart.milliseconds() >= timeoutMs) {
                        reason[0] = StopReason.TIMEOUT;
                    }
                    return reason[0] != null;
                })
                .setEnd(endCondition -> {
                    // An interrupted Ivy sequence also ends the stages after the current one,
                    // which never started. Ignore those, so telemetry names the stage that ran.
                    if (!running[0]) return;
                    running[0] = false;
                    lastResult = stageState + " " + (endCondition == EndCondition.NATURALLY ? reason[0] : endCondition);
                    onEnd.accept(endCondition, reason[0]);
                    hold();
                })
                .requiring(this);
    }

    @Override
    public void registerNamedCommands() {
        // Named commands are plain Runnables, so this one hands the shot to the Ivy scheduler.
        // QUEUE, not CANCEL: a marker that fires while the arm is homing or mid-shot waits its
        // turn instead of being dropped. Each "fire" marker is one shot.
        NamedCommands.registerCommand("fire",
                () -> shot().setConflictBehavior(ConflictBehavior.QUEUE).schedule());
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        int ticks1 = catapult1.getCurrentPosition();
        int ticks2 = catapult2.getCurrentPosition();
        telemetry.addData("Catapult", "%s%s  ticks %d / %d  (arm %.0f°)  power %.2f",
                state, homed ? "" : " (NOT HOMED)", ticks1, ticks2, armDegrees(position()), catapult1.getPower());
        telemetry.addData("Catapult last stage", lastResult);
        if (state == State.HOMING) {
            telemetry.addData("Catapult amps", "%.2f", currentAmps());
        }
        if (Math.abs(ticks1 - ticks2) > ENCODER_MISMATCH_TICKS) {
            telemetry.addLine("WARNING: catapult encoders disagree. Check both encoder cables.");
        }
    }
}
