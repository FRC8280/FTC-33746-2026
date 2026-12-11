package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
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
 *   2. robot.fireOnTip(FLIP_WAIT_MS): shoot as soon as the HIVE tag shows (or at FLIP_WAIT_MS), and
 *      move on the moment the ball is out.
 *   3. ScoreOneStartDownPart2.turt: everything after that shot.
 *
 * Part 2's start point must be where part 1 ends. Move the waiting spot in both files.
 * Both exports read their .turt from TeamCode/src/main/assets/AutoPaths/ at INIT, so deploy with
 * the normal TeamCode configuration after saving (Sloth doesn't reload asset files).
 */
@Configurable
@Autonomous(name = "2 Duet - Limelight Start:Dn", group = "Competition", preselectTeleOp = "TeleOp")

public class ScoreOneStartDownAuto extends TurtleTracerAuto {
    /**
     * How long this Auto waits for the flip (for the first tag to show) before it shoots anyway.
     * Read at INIT, so change it in Panels before pressing INIT.
     */
    public static long FLIP_WAIT_MS = 15000;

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
        return sequential(part1.command(), robot.fireOnTip(FLIP_WAIT_MS), part2.command());
    }
}
