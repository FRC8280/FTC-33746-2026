package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.turtletracerlib.pathing.NamedCommands;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * One intake motor plus two servos that drop the flower extraction bar.
 *
 * The bar has three positions:
 *   UP      retracted
 *   DOWN    picks up everything
 *   FILTER  picks up the smaller pollen and lets the larger nectar pass
 *
 * The roller and the extraction bar are separate requirements. If both used {@code this},
 * pressing the bumper to drop the bar would interrupt the trigger command that runs the roller.
 */
@Configurable
@Disabled
public class IntakeSubsystem implements Subsystem {
    // Robot Configuration names
    public static final String INTAKE_MOTOR = "intake";
    public static final String EXTRACTOR_LEFT = "extractorLeft";
    public static final String EXTRACTOR_RIGHT = "extractorRight";

    // Motor: goBILDA 5203 Yellow Jacket, 13.7:1, 435 RPM. 384.5 encoder ticks per output-shaft turn.
    public static final double TICKS_PER_OUTPUT_REV = 384.5;

    public static double TRIGGER_DEADBAND = 0.05;
    /** The trigger counts as held past this. */
    public static double INTAKE_TRIGGER_PRESS = 0.2;
    /** The set speed the roller runs at, in TeleOp and in Auto. */
    public static double INTAKE_POWER = 1.0;
    public static double REVERSE_POWER = -0.8;

    // Servo positions, one set per servo so small differences between the two can be tuned out.
    // Tune them with the robot on blocks (2b. Intake Test) so the bar can't hit anything.
    // The right servo is reversed in code, so its numbers should land close to the left's.
    public static double LEFT_UP = 0.55;//0.13;
    public static double LEFT_DOWN = 0.06;//0.42;
    /** Where pollen gets picked up and nectar doesn't. */
    public static double LEFT_FILTER = 0.25;//0.33;

    public static double RIGHT_UP = 0.5;//0.12;
    public static double RIGHT_DOWN = 0.025;//0.42;
    public static double RIGHT_FILTER = 0.25;//0.33;

    /**
     * While the roller pulls in and the bar is UP, each servo tilts this far toward DOWN, in servo
     * units (0.01 is about 3° on a 300° servo), to fit the intake geometry. Set separately so both
     * sides of the bar can be evened out. It goes back to UP when the roller stops or reverses. 0 = no tilt.
     */
    public static double LEFT_INTAKE_TILT = 0.045;
    public static double RIGHT_INTAKE_TILT = 0.05;

    // ---- Pollen shake (TeleOp dpad down, Auto "shakePollen"): the bar rocks around wherever it is.
    /** How far each servo swings either side of its position, in servo units (0.01 is about 3° on a 300° servo). 0 = no rocking. */
    public static double SHAKE_SERVO_AMPLITUDE = 0.0;
    /** Time for one full rock (out, back, the other way, back). */
    public static double SHAKE_SERVO_PERIOD_MS = 250;
    /** How long the Auto version shakes. TeleOp shakes as long as dpad down is held. */
    public static double SHAKE_AUTO_MS = 1500;

    public enum Extractor { UP, DOWN, FILTER }

    /** Requirement for commands that drive the roller motor. */
    public final Object roller = new Object();
    /** Requirement for commands that move the extraction bar servos. */
    public final Object extractor = new Object();

    private final DcMotorEx intakeMotor;
    private final Servo extractorLeft, extractorRight;
    private Extractor extractorPosition = Extractor.UP;
    private boolean shaking = false;
    private boolean tilted = false;
    private long shakeStartNanos;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD); // positive power should pull game pieces in
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // With an encoder, RUN_USING_ENCODER makes setPower() a speed request, so the roller
        // keeps its speed when it's loaded instead of bogging down.
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        extractorLeft = hardwareMap.get(Servo.class, EXTRACTOR_LEFT);
        extractorRight = hardwareMap.get(Servo.class, EXTRACTOR_RIGHT);
        // The servos face each other, so one is reversed and their positions stay close to each other.
        extractorRight.setDirection(Servo.Direction.REVERSE);
    }

    public void setRollerPower(double power) {
        intakeMotor.setPower(power);
        // Only move the servos when the tilt changes: TeleOp calls this every loop.
        boolean tilt = power > TRIGGER_DEADBAND;
        if (tilt != tilted) {
            tilted = tilt;
            if (!shaking) applyExtractorServos(0);
        }
    }

    public boolean isRunning() {
        return Math.abs(intakeMotor.getPower()) > TRIGGER_DEADBAND;
    }

    public void setExtractor(Extractor position) {
        extractorPosition = position;
        applyExtractorServos(0);
    }

    /** Sends the servos to the bar's position, plus the intake tilt (at UP) and a shake offset. */
    private void applyExtractorServos(double shakeOffset) {
        double left = leftPosition(extractorPosition) + shakeOffset;
        double right = rightPosition(extractorPosition) + shakeOffset;
        if (tilted && extractorPosition == Extractor.UP) {
            // Toward DOWN, whichever way that is for each servo.
            left += Math.signum(LEFT_DOWN - LEFT_UP) * LEFT_INTAKE_TILT;
            right += Math.signum(RIGHT_DOWN - RIGHT_UP) * RIGHT_INTAKE_TILT;
        }
        setExtractorServos(Range.clip(left, 0, 1), Range.clip(right, 0, 1));
    }

    private static double leftPosition(Extractor position) {
        switch (position) {
            case DOWN:   return LEFT_DOWN;
            case FILTER: return LEFT_FILTER;
            case UP:
            default:     return LEFT_UP;
        }
    }

    private static double rightPosition(Extractor position) {
        switch (position) {
            case DOWN:   return RIGHT_DOWN;
            case FILTER: return RIGHT_FILTER;
            case UP:
            default:     return RIGHT_UP;
        }
    }

    /**
     * Start rocking the bar SHAKE_SERVO_AMPLITUDE either side of its position, to shake pollen loose.
     * It follows the bar: if the bar moves to UP / DOWN / FILTER mid-shake, it rocks around the new spot.
     */
    public void startShake() {
        shaking = true;
        shakeStartNanos = System.nanoTime();
    }

    /** Stop rocking and put the bar back exactly on its position. */
    public void stopShake() {
        if (!shaking) return;
        shaking = false;
        setExtractor(extractorPosition);
    }

    public boolean isShaking() {
        return shaking;
    }

    @Override
    public void periodic() {
        if (!shaking) return;
        double t = (System.nanoTime() - shakeStartNanos) / 1e6;
        double offset = SHAKE_SERVO_AMPLITUDE * Math.sin(2 * Math.PI * t / Math.max(SHAKE_SERVO_PERIOD_MS, 20));
        // The right servo is reversed in code, so the same offset moves both sides of the bar the same way.
        applyExtractorServos(offset);
    }

    public Extractor extractorPosition() {
        return extractorPosition;
    }

    /** Puts each servo at a raw position. The Intake Test uses it to find UP / DOWN / FILTER. */
    public void setExtractorServos(double left, double right) {
        extractorLeft.setPosition(left);
        extractorRight.setPosition(right);
    }

    /** The last position sent to the left servo. */
    public double leftServoPosition() {
        return extractorLeft.getPosition();
    }

    /** The last position sent to the right servo. */
    public double rightServoPosition() {
        return extractorRight.getPosition();
    }

    // The bar goes to UP at INIT so it holds the starting configuration instead of dropping
    // under gravity before the match starts.
    @Override
    public void init() {
        setExtractor(Extractor.UP);
    }

    @Override
    public void stop() {
        shaking = false;
        setRollerPower(0);
    }

    // ---------------------------------------------------------------- commands

    /**
     * TeleOp: hold the trigger, or hold {@code alsoRun} (the bar buttons), to run the roller at
     * INTAKE_POWER. Hold reverse to run it backward (to clear a jam). Reverse wins over both.
     */
    public Command driverControl(DoubleSupplier trigger, BooleanSupplier reverse, BooleanSupplier alsoRun) {
        return infinite(() -> {
            if (reverse.getAsBoolean()) {
                setRollerPower(REVERSE_POWER);
            } else if (trigger.getAsDouble() > INTAKE_TRIGGER_PRESS || alsoRun.getAsBoolean()) {
                setRollerPower(INTAKE_POWER);
            } else {
                setRollerPower(0);
            }
        })
                .requiring(roller)
                .setEnd(endCondition -> setRollerPower(0));
    }

    public Command run(double power) {
        return instant(() -> setRollerPower(power)).requiring(roller);
    }

    /**
     * TeleOp: the bar is DOWN only while the button is held, UP when it's released. (FILTER is
     * Auto only now, through the extractorFilter marker.) The servos are only sent a new position
     * when the target changes.
     */
    public Command holdControl(BooleanSupplier down) {
        return infinite(() -> {
            Extractor target = down.getAsBoolean() ? Extractor.DOWN : Extractor.UP;
            if (target != extractorPosition) setExtractor(target);
        }).requiring(extractor);
    }

    /** Intake Test: UP goes to DOWN; DOWN or FILTER goes back UP. */
    public Command toggleExtractor() {
        return instant(() -> setExtractor(extractorPosition == Extractor.UP ? Extractor.DOWN : Extractor.UP))
                .requiring(extractor);
    }

    /** Intake Test: FILTER goes back UP; UP or DOWN goes to FILTER. */
    public Command toggleFilter() {
        return instant(() -> setExtractor(extractorPosition == Extractor.FILTER ? Extractor.UP : Extractor.FILTER))
                .requiring(extractor);
    }

    public Command extractorTo(Extractor position) {
        return instant(() -> setExtractor(position)).requiring(extractor);
    }

    @Override
    public void registerNamedCommands() {
        NamedCommands.registerCommand("intakeOn", () -> setRollerPower(INTAKE_POWER));
        NamedCommands.registerCommand("intakeOff", () -> setRollerPower(0));
        NamedCommands.registerCommand("intakeReverse", () -> setRollerPower(REVERSE_POWER));
        NamedCommands.registerCommand("extractorDown", () -> setExtractor(Extractor.DOWN));
        NamedCommands.registerCommand("extractorFilter", () -> setExtractor(Extractor.FILTER));
        NamedCommands.registerCommand("extractorUp", () -> setExtractor(Extractor.UP));
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        // Full power should read close to 435 RPM with nothing in the intake.
        telemetry.addData("Intake", "power %.2f  %.0f RPM  ticks %d",
                intakeMotor.getPower(), intakeMotor.getVelocity() / TICKS_PER_OUTPUT_REV * 60,
                intakeMotor.getCurrentPosition());
        telemetry.addData("Extractor", "%s%s%s  (L %.2f  R %.2f)", extractorPosition,
                tilted && extractorPosition == Extractor.UP ? " tilted" : "", shaking ? " shaking" : "",
                leftServoPosition(), rightServoPosition());
    }
}
