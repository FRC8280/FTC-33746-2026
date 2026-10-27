package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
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
 * markers, the loop, saving the final pose for TeleOp, and shutting everything off.
 */
public abstract class TurtleTracerAuto extends LinearOpMode {
    protected Robot robot;

    protected abstract Alliance alliance();

    /**
     * Build the autonomous command. Named commands are already registered when this runs.
     * The Turtle Tracer export sets the starting pose itself.
     */
    protected abstract Command routine(Robot robot) throws Exception;

    @Override
    public void runOpMode() {
        Scheduler.reset();
        robot = new Robot(hardwareMap, telemetry, alliance(), Robot.lastPose);
        robot.registerNamedCommands();

        Command routine;
        try {
            routine = routine(robot);
        } catch (Exception e) {
            // Usually a missing .turt file in TeamCode/src/main/assets/AutoPaths/
            telemetry.addLine("Could not build the auto:");
            telemetry.addLine(String.valueOf(e));
            telemetry.update();
            waitForStart();
            return;
        }

        // Keep odometry running during init so you can check the start pose before the match.
        while (opModeInInit()) {
            robot.clearBulkCache();
            robot.drive.periodic();
            telemetry.addLine("Ready. Push the catapult arm DOWN before START (encoders zero at START).");
            robot.drive.telemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) return;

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
            Scheduler.reset();
            robot.stop();
        }
    }
}
