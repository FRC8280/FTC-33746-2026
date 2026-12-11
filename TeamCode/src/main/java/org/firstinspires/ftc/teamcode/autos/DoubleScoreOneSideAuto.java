package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.autos.paths.DoubleScoreOneSide;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Runs the Turtle Tracer export autos/paths/DoubleScoreOneSide.java, which reads its poses from
 * TeamCode/src/main/assets/AutoPaths/DoubleScoreOneSide.turt at INIT.
 *
 * Moving a point in Turtle Tracer: save the .turt, then deploy with the normal TeamCode
 * configuration (Sloth doesn't reload asset files). Adding or removing paths, waits, turns or
 * markers, or moving a curve's control point: re-export DoubleScoreOneSide.java too.
 */
@Autonomous(name = "0 Double Score Solo Start:Up", group = "Competition", preselectTeleOp = "TeleOp")
public class DoubleScoreOneSideAuto extends TurtleTracerAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Command routine(Robot robot) throws Exception {
        return new DoubleScoreOneSide(robot.drive.follower(), hardwareMap).command();
    }
}
