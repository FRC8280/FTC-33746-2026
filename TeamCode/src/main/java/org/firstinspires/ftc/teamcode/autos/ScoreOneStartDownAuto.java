package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.autos.paths.ScoreOneStartDownPart1;
import org.firstinspires.ftc.teamcode.autos.paths.ScoreOneStartDownPart2;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Two Turtle Tracer files with the partner-tip shot between them:
 *
 *   1. ScoreOneStartDownPart1.turt: start, then to the spot where we wait for the tip.
 *   2. robot.fireOnTip(): shoot as soon as the HIVE tag shows (or at FIRE_IF_TAG_WAIT_MS), and
 *      move on the moment the ball is out.
 *   3. ScoreOneStartDownPart2.turt: everything after that shot.
 *
 * Part 2's start point must be where part 1 ends. Move the waiting spot in both files.
 * Both exports read their .turt from TeamCode/src/main/assets/AutoPaths/ at INIT, so deploy with
 * the normal TeamCode configuration after saving (Sloth doesn't reload asset files).
 */
@Autonomous(name = "Score One Start:Down", group = "Competition", preselectTeleOp = "TeleOp")

@Disabled
public class ScoreOneStartDownAuto extends TurtleTracerAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Command routine(Robot robot) throws Exception {
        // Each export sets the robot's pose when it's built. Build part 2 first so part 1's start
        // pose, where the robot really is, is the one that sticks.
        ScoreOneStartDownPart2 part2 = new ScoreOneStartDownPart2(robot.drive.follower(), hardwareMap);
        ScoreOneStartDownPart1 part1 = new ScoreOneStartDownPart1(robot.drive.follower(), hardwareMap);
        return sequential(part1.command(), robot.fireOnTip(), part2.command());
    }
}
