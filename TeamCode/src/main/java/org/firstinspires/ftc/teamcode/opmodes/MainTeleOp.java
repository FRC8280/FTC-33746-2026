package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.ButtonBindings;

/**
 * Driver controls (gamepad 1)
 *
 *   Left stick          drive / strafe
 *   Right stick X       turn
 *   Left trigger        intake (harder press = faster)
 *   Left bumper         drop / raise the flower extraction bar
 *   Right bumper        fire the catapult
 *   Options             reset heading (field-centric only)
 *
 * Subclasses pick the alliance, which sets the LED color.
 */
public abstract class MainTeleOp extends LinearOpMode {
    protected abstract Alliance alliance();

    @Override
    public void runOpMode() {
        Scheduler.reset();
        Robot robot = new Robot(hardwareMap, telemetry, alliance(), Robot.lastPose);

        ButtonBindings bindings = new ButtonBindings()
                .onPress(() -> gamepad1.left_bumper, robot.intake::toggleExtractor)
                .onPress(() -> gamepad1.right_bumper, robot.shooter::fire)
                .onPress(() -> gamepad1.options, robot.drive::resetHeading);

        telemetry.addLine("Ready. Catapult arm must be DOWN (encoders zero at init).");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        robot.start();
        Scheduler.schedule(
                robot.drive.teleopDrive(
                        () -> -gamepad1.left_stick_y,
                        () -> -gamepad1.left_stick_x,
                        () -> -gamepad1.right_stick_x),
                robot.intake.triggerControl(() -> gamepad1.left_trigger),
                bindings.command()
        );

        try {
            while (opModeIsActive()) {
                robot.clearBulkCache();
                Scheduler.execute();
                robot.periodic();
                robot.telemetry();
            }
        } finally {
            Scheduler.reset();
            robot.stop();
        }
    }
}
