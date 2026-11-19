package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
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

    // Servo positions. Tune these with the robot on blocks so the bar can't hit anything.
    public static double EXTRACTOR_UP = 0.15;
    public static double EXTRACTOR_DOWN = 0.5;
    /** Placeholder: set it where pollen gets picked up and nectar doesn't. */
    public static double EXTRACTOR_FILTER = 0.33;

    public enum Extractor { UP, DOWN, FILTER }

    /** Requirement for commands that drive the roller motor. */
    public final Object roller = new Object();
    /** Requirement for commands that move the extraction bar servos. */
    public final Object extractor = new Object();

    private final DcMotorEx intakeMotor;
    private final Servo extractorLeft, extractorRight;
    private Extractor extractorPosition = Extractor.UP;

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
        // The servos face each other, so one is reversed and both can use the same positions.
        extractorRight.setDirection(Servo.Direction.REVERSE);
    }

    public void setRollerPower(double power) {
        intakeMotor.setPower(power);
    }

    public boolean isRunning() {
        return Math.abs(intakeMotor.getPower()) > TRIGGER_DEADBAND;
    }

    public void setExtractor(Extractor position) {
        extractorPosition = position;
        double servoPosition;
        switch (position) {
            case DOWN:
                servoPosition = EXTRACTOR_DOWN;
                break;
            case FILTER:
                servoPosition = EXTRACTOR_FILTER;
                break;
            case UP:
            default:
                servoPosition = EXTRACTOR_UP;
                break;
        }
        extractorLeft.setPosition(servoPosition);
        extractorRight.setPosition(servoPosition);
    }

    public Extractor extractorPosition() {
        return extractorPosition;
    }

    /** For the Intake Test only: put both servos at a raw position to find UP / DOWN / FILTER. */
    public void setExtractorServos(double servoPosition) {
        extractorLeft.setPosition(servoPosition);
        extractorRight.setPosition(servoPosition);
    }

    // The bar goes to UP at INIT so it holds the starting configuration instead of dropping
    // under gravity before the match starts.
    @Override
    public void init() {
        setExtractor(Extractor.UP);
    }

    @Override
    public void stop() {
        setRollerPower(0);
    }

    // ---------------------------------------------------------------- commands

    /**
     * TeleOp: hold the trigger to run the roller at INTAKE_POWER, hold reverse to run it backward
     * (to clear a jam). Reverse wins if both are held.
     */
    public Command driverControl(DoubleSupplier trigger, BooleanSupplier reverse) {
        return infinite(() -> {
            if (reverse.getAsBoolean()) {
                setRollerPower(REVERSE_POWER);
            } else {
                setRollerPower(trigger.getAsDouble() > INTAKE_TRIGGER_PRESS ? INTAKE_POWER : 0);
            }
        })
                .requiring(roller)
                .setEnd(endCondition -> setRollerPower(0));
    }

    public Command run(double power) {
        return instant(() -> setRollerPower(power)).requiring(roller);
    }

    /** Right bumper: UP goes to DOWN; DOWN or FILTER goes back UP. */
    public Command toggleExtractor() {
        return instant(() -> setExtractor(extractorPosition == Extractor.UP ? Extractor.DOWN : Extractor.UP))
                .requiring(extractor);
    }

    /** X button: FILTER goes back UP; UP or DOWN goes to FILTER. */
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
        telemetry.addData("Extractor", extractorPosition);
    }
}
