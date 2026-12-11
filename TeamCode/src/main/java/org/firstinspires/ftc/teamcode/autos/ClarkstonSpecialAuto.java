package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.autos.paths.ClarkstonSpecial;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Runs the Turtle Tracer export autos/paths/ClarkstonSpecial.java, which reads its poses from
 * TeamCode/src/main/assets/AutoPaths/ClarkstonSpecial.turt at INIT.
 *
 * Moving a point in Turtle Tracer: save the .turt, then deploy with the normal TeamCode
 * configuration (Sloth doesn't reload asset files). Adding or removing paths, waits, turns or
 * markers, or moving a curve's control point: re-export ClarkstonSpecial.java too.
 */
@Autonomous(name = "4 Clarkston Special", group = "Competition", preselectTeleOp = "TeleOp")
public class ClarkstonSpecialAuto extends TurtleTracerAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Command routine(Robot robot) throws Exception {
        return new ClarkstonSpecial(robot.drive.follower(), hardwareMap).command();
    }
}
