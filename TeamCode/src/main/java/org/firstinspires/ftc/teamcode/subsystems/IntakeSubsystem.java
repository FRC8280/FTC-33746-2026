package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.turtletracerlib.pathing.NamedCommands;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.function.DoubleSupplier;

/**
 * One intake motor plus two servos that drop the flower extraction bar.
 *
 * The roller and the extraction bar are separate requirements. If both used {@code this},
 * pressing the bumper to drop the bar would interrupt the trigger command that runs the roller.
 */
public class IntakeSubsystem implements Subsystem {
    public static double TRIGGER_DEADBAND = 0.05;
    public static double AUTO_INTAKE_POWER = 1.0;
    public static double REVERSE_POWER = -0.8;

    // Servo positions. Tune these with the robot on blocks so the bar can't hit anything.
    public static double EXTRACTOR_UP = 0.15;
    public static double EXTRACTOR_DOWN = 0.65;

    /** Requirement for commands that drive the roller motor. */
    public final Object roller = new Object();
    /** Requirement for commands that move the extraction bar servos. */
    public final Object extractor = new Object();

    private final DcMotorEx intakeMotor;
    private final Servo extractorLeft, extractorRight;
    private boolean extractorDown = false;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD); // positive power should pull game pieces in
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // With an encoder, RUN_USING_ENCODER makes setPower() a speed request, so the roller
        // keeps its speed when it's loaded instead of bogging down.
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        extractorLeft = hardwareMap.get(Servo.class, "extractorLeft");
        extractorRight = hardwareMap.get(Servo.class, "extractorRight");
        // The servos face each other, so one is reversed and both can use the same positions.
        extractorRight.setDirection(Servo.Direction.REVERSE);
    }

    public void setRollerPower(double power) {
        intakeMotor.setPower(power);
    }

    public boolean isRunning() {
        return Math.abs(intakeMotor.getPower()) > TRIGGER_DEADBAND;
    }

    public void setExtractorDown(boolean down) {
        extractorDown = down;
        double position = down ? EXTRACTOR_DOWN : EXTRACTOR_UP;
        extractorLeft.setPosition(position);
        extractorRight.setPosition(position);
    }

    public boolean isExtractorDown() {
        return extractorDown;
    }

    // Servos are not moved in init; the bar goes to UP when the match starts.
    @Override
    public void start() {
        setExtractorDown(false);
    }

    @Override
    public void stop() {
        setRollerPower(0);
    }

    // ---------------------------------------------------------------- commands

    /** TeleOp: roller power follows the trigger (0 = off, fully pressed = full speed). */
    public Command triggerControl(DoubleSupplier trigger) {
        return infinite(() -> {
            double value = trigger.getAsDouble();
            setRollerPower(value > TRIGGER_DEADBAND ? value : 0);
        })
                .requiring(roller)
                .setEnd(endCondition -> setRollerPower(0));
    }

    public Command run(double power) {
        return instant(() -> setRollerPower(power)).requiring(roller);
    }

    public Command toggleExtractor() {
        return instant(() -> setExtractorDown(!extractorDown)).requiring(extractor);
    }

    public Command extractorDown() {
        return instant(() -> setExtractorDown(true)).requiring(extractor);
    }

    public Command extractorUp() {
        return instant(() -> setExtractorDown(false)).requiring(extractor);
    }

    @Override
    public void registerNamedCommands() {
        NamedCommands.registerCommand("intakeOn", () -> setRollerPower(AUTO_INTAKE_POWER));
        NamedCommands.registerCommand("intakeOff", () -> setRollerPower(0));
        NamedCommands.registerCommand("intakeReverse", () -> setRollerPower(REVERSE_POWER));
        NamedCommands.registerCommand("extractorDown", () -> setExtractorDown(true));
        NamedCommands.registerCommand("extractorUp", () -> setExtractorDown(false));
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Intake", "power %.2f  velocity %.0f t/s  ticks %d",
                intakeMotor.getPower(), intakeMotor.getVelocity(), intakeMotor.getCurrentPosition());
        telemetry.addData("Extractor", extractorDown ? "DOWN" : "UP");
    }
}
