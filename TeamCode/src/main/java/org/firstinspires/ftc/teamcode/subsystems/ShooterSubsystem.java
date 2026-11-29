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
 * This version uses the encoders so one button press does the whole shot:
 *   1. Launch until the arm reaches LAUNCH_TICKS, at the power for how many balls are loaded
 *      (like the BIOBUZZ Everybot: 4 balls = full power, fewer balls = a little less).
 *   2. Retract until the arm is back below HOME_TICKS.
 *   3. Hold. The rubber bands go over center at the bottom, so holding needs no power.
 *
 * Every stage also stops if the encoders say the arm has STALLED (powered but not moving),
 * so a jam or a target set past the hard stop can't hold the motors at full power.
 *
 * Homing: at START the arm drives down until it is pressing on the bottom stop
 * (the encoders stop moving), then the encoders are zeroed there.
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

    // Launch power by how many balls are loaded. The ratios are from the BIOBUZZ Everybot.
    public static double LAUNCH_POWER_4_BALLS = 1.0;
    public static double LAUNCH_POWER_3_BALLS = 0.96;
    public static double LAUNCH_POWER_2_BALLS = 0.89;
    public static double LAUNCH_POWER_1_BALL = 0.85;

    // Retract and homing need full power to pull the arm back past center against the bands.
    public static double RETRACT_POWER = -1.0;
    public static double RETRACT_SLOW_POWER = -1.0;
    /** 0: the bands are over center at the bottom and hold the arm down with the motors off. */
    public static double HOLD_POWER = 0;
    public static double HOME_POWER = -1.0;

    // Tune: read "Catapult" ticks in telemetry while moving the arm by hand.
    // Telemetry also shows the arm angle, using TICKS_PER_OUTPUT_REV and ARM_GEAR_RATIO.
    /** About 60°. The top stop is at about 159 ticks; the arm carries past this after power is cut. */
    public static int LAUNCH_TICKS = 125;

    /** {@link #waitForBallOut} gives up after this long, so a shot that never starts can't stall an auto. */
    public static long BALL_OUT_TIMEOUT_MS = 1500;
    /** Below this (about 38°), retract switches to RETRACT_SLOW_POWER. */
    public static int SLOWDOWN_TICKS = 80;
    /** About 8°. */
    public static int HOME_TICKS = 16;

    /**
     * Homing also ends when either motor draws at least this much. Set above anything a motor can
     * draw (a stalled 5203 draws about 9.2 A at full power), so only stall detection ends homing:
     * with the bands on, the current while the arm is still moving down was too close to the
     * current on the stop to tell them apart.
     */
    public static double HOME_CURRENT_AMPS = 20;

    /**
     * Slower than this (ticks/second) counts as "not moving". Full speed is about 2,800 t/s;
     * the arm moves far faster than this whenever it is being driven, so 30 t/s (about 2 RPM) is clearly stopped.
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
     * in progress, so a second press is harmless.
     *
     * Scheduled on its own (TeleOp), it is ignored while the shooter is busy, homing included:
     * CANCEL means "if the shooter is busy, don't start this one". Used inside an auto routine,
     * it waits for homing to finish first.
     *
     * @param balls how many balls are loaded (1 to 4); picks the launch power
     */
    public Command fire(int balls) {
        return shot(balls).setConflictBehavior(ConflictBehavior.CANCEL);
    }

    /** A full-power shot. Autos use this: nothing tells the robot how many balls are loaded. */
    public Command fire() {
        return fire(4);
    }

    private CommandBuilder shot(int balls) {
        return sequential(
                waitUntil(() -> state != State.HOMING),
                conditional(this::isReady,
                        sequential(launch(balls), retract()),
                        instant(() -> {})));
    }

    /** Read when the shot starts, so a change in Panels applies to the next shot. */
    private static double launchPower(int balls) {
        switch (balls) {
            case 1: return LAUNCH_POWER_1_BALL;
            case 2: return LAUNCH_POWER_2_BALLS;
            case 3: return LAUNCH_POWER_3_BALLS;
            default: return LAUNCH_POWER_4_BALLS;
        }
    }

    /** Drive down until the arm is on the bottom stop, then zero the encoders there. */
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

    private Command launch(int balls) {
        return stage(State.LAUNCHING, () -> launchPower(balls), () -> position() >= LAUNCH_TICKS,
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
        // turn instead of being dropped. Each "fire" marker is one full-power (4-ball) shot.
        NamedCommands.registerCommand("fire", () -> markerShot().schedule());
    }

    /**
     * Ends as soon as the arm finishes its launch stroke (the ball is gone and the robot can drive),
     * without waiting for the arm to come back down. Start it right after scheduling a shot. If no
     * launch happens within BALL_OUT_TIMEOUT_MS, it ends anyway. Reserves nothing, so it never
     * blocks the shot it's watching.
     */
    public Command waitForBallOut() {
        boolean[] launched = {false};
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    launched[0] = false;
                    timer.reset();
                })
                .setDone(() -> {
                    if (state == State.LAUNCHING) launched[0] = true;
                    return (launched[0] && state != State.LAUNCHING) || timer.milliseconds() > BALL_OUT_TIMEOUT_MS;
                });
    }

    /** The shot a marker fires: full power (4 balls), queued behind a shot or homing already running. */
    public Command markerShot() {
        return shot(4).setConflictBehavior(ConflictBehavior.QUEUE);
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
