package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.autos.paths.SingleScorePark;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Runs the Turtle Tracer export autos/paths/SingleScorePark.java, which reads its poses from
 * TeamCode/src/main/assets/AutoPaths/SingleScorePark.turt at INIT.
 *
 * Moving a point in Turtle Tracer: save the .turt, then deploy with the normal TeamCode
 * configuration (Sloth doesn't reload asset files). Adding or removing paths, waits, turns or
 * markers, or moving a curve's control point: re-export SingleScorePark.java too.
 */
@Autonomous(name = "Single Score Park", group = "Competition", preselectTeleOp = "TeleOp")
@Disabled
public class SingleScoreParkAuto extends TurtleTracerAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Command routine(Robot robot) throws Exception {
        return new SingleScorePark(robot.drive.follower(), hardwareMap).command();
    }
}
