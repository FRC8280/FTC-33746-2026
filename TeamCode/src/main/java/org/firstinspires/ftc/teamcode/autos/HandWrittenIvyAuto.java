package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * The same kind of auto written by hand with the subsystem commands, no Turtle Tracer.
 * Good for a first test after tuning: drive 24" forward, shoot, intake on the way back.
 */
@Autonomous(name = "Hand-Written Ivy Auto", group = "Samples", preselectTeleOp = "TeleOp")
@Disabled
public class HandWrittenIvyAuto extends TurtleTracerAuto {
    private final PoseFactory p = PoseFactory.degrees();

    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Command routine(Robot robot) {
        Pose start = p.of(72, 72, 0);
        Pose forward = p.of(96, 72, 0);
        robot.drive.follower().setPose(start);

        Path driveOut = line(start, forward).constant(Math.toRadians(0));
        Path driveBack = line(forward, start).constant(Math.toRadians(0));

        return sequential(
                robot.drive.follow(driveOut),
                robot.shooter.fire(), // finishes once the arm is back down
                parallel(
                        robot.drive.follow(driveBack),
                        sequential(
                                robot.intake.extractorTo(IntakeSubsystem.Extractor.DOWN),
                                robot.intake.run(1.0),
                                waitMs(1500),
                                robot.intake.run(0),
                                robot.intake.extractorTo(IntakeSubsystem.Extractor.UP)
                        )
                )
        );
    }
}
