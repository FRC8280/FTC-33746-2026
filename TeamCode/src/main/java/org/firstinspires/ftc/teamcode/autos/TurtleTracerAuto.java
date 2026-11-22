package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.turtletracerlib.pathing.NamedCommands;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.LedSubsystem;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Base class for every autonomous. A new auto is one small subclass:
 *
 * <pre>
 * &#64;Autonomous(name = "Blue Close", group = "Competition")
 * public class BlueClose extends TurtleTracerAuto {
 *     protected Alliance alliance() { return Alliance.BLUE; }
 *
 *     protected Command routine(Robot robot) throws Exception {
 *         return new BlueClosePaths(robot.drive.follower(), hardwareMap).command();
 *     }
 * }
 * </pre>
 *
 * where BlueClosePaths is the file Turtle Tracer exported (Export Code, then Sequential, then Ivy).
 * You can also wrap the export with robot actions:
 * {@code sequential(paths.command(), robot.shooter.fire())}.
 *
 * This class handles everything around the routine: Scheduler reset, named commands for event
 * markers, the loop, saving the final pose and alliance for TeleOp, and shutting everything off.
 *
 * The same paths can run from either side of the field. During init the LEDs show alliance(),
 * and X (red) / Y (blue) change the LED color to the alliance the robot is really on, without
 * changing the paths. TeleOp gets both.
 */
public abstract class TurtleTracerAuto extends LinearOpMode {
    protected Robot robot;

    /** The side this Auto's paths are drawn for. Also the LED color unless X / Y change it in init. */
    protected abstract Alliance alliance();

    /**
     * Build the autonomous command. Named commands are already registered when this runs.
     * The Turtle Tracer export sets the starting pose itself.
     */
    protected abstract Command routine(Robot robot) throws Exception;

    @Override
    public void runOpMode() {
        Scheduler.reset();
        // The routine sets the real start pose (Turtle Tracer exports do it in their constructor).
        robot = new Robot(hardwareMap, telemetry, alliance(), Pose.zero());
        robot.init(); // extraction bar to UP
        robot.registerNamedCommands();

        Command routine;
        try {
            routine = withoutRequirements(routine(robot));
        } catch (Exception e) {
            // Usually a missing .turt file in TeamCode/src/main/assets/AutoPaths/
            telemetry.addLine("Could not build the auto:");
            telemetry.addLine(String.valueOf(e));
            telemetry.update();
            waitForStart();
            return;
        }

        // A marker name that doesn't match one of these silently does nothing, so list them.
        String markerNames = String.join(", ", NamedCommands.getAllCommandNames());

        // Keep odometry running during init so you can check the start pose before the match.
        // The LEDs show the alliance color, a quick check that the right auto and side are set.
        Alliance ledAlliance = alliance();
        while (opModeInInit()) {
            robot.clearBulkCache();
            robot.drive.periodic();
            if (gamepad1.x || gamepad1.y) {
                ledAlliance = gamepad1.x ? Alliance.RED : Alliance.BLUE;
                robot.leds.setAlliance(ledAlliance);
            }
            robot.leds.show(LedSubsystem.Pattern.ALLIANCE);
            telemetry.addData("Alliance (LEDs)", "%s   X = Red   Y = Blue", ledAlliance);
            telemetry.addData("Paths drawn for", alliance());
            telemetry.addLine("Ready. The catapult homes itself at START.");
            telemetry.addData("Marker names", markerNames);
            robot.drive.telemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) {
            robot.leds.stop();
            return;
        }

        robot.start();
        Scheduler.schedule(routine);

        try {
            while (opModeIsActive()) {
                robot.clearBulkCache();
                Scheduler.execute();
                robot.periodic();
                robot.telemetry();
            }
        } finally {
            Robot.saveAutoEnd(robot.drive.pose(), alliance(), ledAlliance);
            Scheduler.reset();
            robot.stop();
        }
    }

    /**
     * Ivy gives a group every requirement of every command inside it, for the group's whole run.
     * Scheduled directly, an auto that fires the catapult at the end would hold the shooter from
     * the first second, and every "fire" marker before then would be rejected.
     *
     * This runs the same routine but reserves nothing at the top level. The commands
     * inside still work the same; fire() itself ignores a second shot while one is in progress.
     */
    private static Command withoutRequirements(Command routine) {
        return Command.build()
                .setStart(routine::start)
                .setExecute(routine::execute)
                .setDone(routine::done)
                .setEnd(routine::end);
    }
}
