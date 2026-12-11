package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.autos.paths.DoubleScoreStartUp25Part1;
import org.firstinspires.ftc.teamcode.autos.paths.DoubleScoreStartUp25Part2;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Two Turtle Tracer files with the partner-flip shot between them:
 *
 *   1. DoubleScoreStartUp25Part1.turt: shoot (flips our HIVE), go reload, and drive to the waiting spot.
 *   2. robot.fireOnTip(): wait for the partner to flip the other HIVE. Shoot as soon as its tags show
 *      and stop moving, or at FIRE_IF_TAG_WAIT_MS if they never show, and move on the moment the
 *      ball is out.
 *   3. DoubleScoreStartUp25Part2.turt: everything after that shot.
 *
 * Part 2's start point must be where part 1 ends. Move the waiting spot in both files.
 * Both exports read their .turt from TeamCode/src/main/assets/AutoPaths/ at INIT, so deploy with
 * the normal TeamCode configuration after saving (Sloth doesn't reload asset files).
 */
@Autonomous(name = "1.1 Duet(2.5 flip) - Initiate- Start:Up", group = "Competition", preselectTeleOp = "TeleOp")
public class DoubleScoreStartUpAuto25 extends TurtleTracerAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Command routine(Robot robot) throws Exception {
        // Each export sets the robot's pose when it's built. Build part 2 first so part 1's start
        // pose, where the robot really is, is the one that sticks.
        DoubleScoreStartUp25Part2 part2 = new DoubleScoreStartUp25Part2(robot.drive.follower(), hardwareMap);
        DoubleScoreStartUp25Part1 part1 = new DoubleScoreStartUp25Part1(robot.drive.follower(), hardwareMap);
        return sequential(part1.command(), robot.fireOnTip(), part2.command());
    }
}


