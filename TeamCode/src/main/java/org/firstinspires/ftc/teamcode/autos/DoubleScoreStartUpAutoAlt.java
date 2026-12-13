package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.autos.paths.DoubleScoreStartUpAltPart1;
import org.firstinspires.ftc.teamcode.autos.paths.DoubleScoreStartUpAltPart2;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * DoubleScoreStartUpAuto with the two reloads swapped: the ground pollen in the corner before the
 * flip wait, the flower after it. Two Turtle Tracer files with the partner-flip shot between them:
 *
 *   1. DoubleScoreStartUpAltPart1.turt: shoot (flips our HIVE), reload from the ground pollen in
 *      the corner, and drive to the waiting spot.
 *   2. robot.fireOnTip(): wait for the partner to flip the other HIVE. Shoot as soon as its tags show
 *      and stop moving, or at FIRE_IF_TAG_WAIT_MS if they never show, and move on the moment the
 *      ball is out.
 *   3. DoubleScoreStartUpAltPart2.turt: reload at the flower, come back, shoot, and park.
 *
 * Part 2's start point must be where part 1 ends. Move the waiting spot in both files.
 * Both exports read their .turt from TeamCode/src/main/assets/AutoPaths/ at INIT, so deploy with
 * the normal TeamCode configuration after saving (Sloth doesn't reload asset files).
 */
@Autonomous(name = "1.2 Duet(3 flip alt) - Initiate- Start:Up", group = "Competition", preselectTeleOp = "TeleOp")
public class DoubleScoreStartUpAutoAlt extends TurtleTracerAuto {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Command routine(Robot robot) throws Exception {
        // Each export sets the robot's pose when it's built. Build part 2 first so part 1's start
        // pose, where the robot really is, is the one that sticks.
        DoubleScoreStartUpAltPart2 part2 = new DoubleScoreStartUpAltPart2(robot.drive.follower(), hardwareMap);
        DoubleScoreStartUpAltPart1 part1 = new DoubleScoreStartUpAltPart1(robot.drive.follower(), hardwareMap);
        return sequential(part1.command(), robot.fireOnTip(), part2.command());
    }
}


