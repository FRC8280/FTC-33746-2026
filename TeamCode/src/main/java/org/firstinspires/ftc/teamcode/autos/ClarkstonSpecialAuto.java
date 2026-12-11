package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.autos.paths.ClarkstonSpecialPart1;
import org.firstinspires.ftc.teamcode.autos.paths.ClarkstonSpecialPart2;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Two Turtle Tracer files with the partner-flip shot between them:
 *
 *   1. ClarkstonSpecialPart1.turt: wait, then drive to the shooting spot.
 *   2. robot.fireOnTip(FLIP_WAIT_MS): wait for the HIVE to flip. Shoot as soon as its tags show and stop
 *      moving, or at FLIP_WAIT_MS if they never show, and move on the moment the ball is out.
 *   3. ClarkstonSpecialPart2.turt: everything after that shot.
 *
 * Part 2's start point must be where part 1 ends. Move the shooting spot in both files.
 * Both exports read their .turt from TeamCode/src/main/assets/AutoPaths/ at INIT, so deploy with
 * the normal TeamCode configuration after saving (Sloth doesn't reload asset files).
 */
@Configurable
@Autonomous(name = "4 Clarkston Special", group = "Competition", preselectTeleOp = "TeleOp")
public class ClarkstonSpecialAuto extends TurtleTracerAuto {
    /**
     * How long this Auto waits for the flip (for the first tag to show) before it shoots anyway.
     * Read at INIT, so change it in Panels before pressing INIT.
     */
    public static long FLIP_WAIT_MS = 10000;

    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Command routine(Robot robot) throws Exception {
        // Each export sets the robot's pose when it's built. Build part 2 first so part 1's start
        // pose, where the robot really is, is the one that sticks.
        ClarkstonSpecialPart2 part2 = new ClarkstonSpecialPart2(robot.drive.follower(), hardwareMap);
        ClarkstonSpecialPart1 part1 = new ClarkstonSpecialPart1(robot.drive.follower(), hardwareMap);
        return sequential(part1.command(), robot.fireOnTip(FLIP_WAIT_MS), part2.command());
    }
}
