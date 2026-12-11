/* ============================================================= *
 *                 Turtle Tracer — Auto-Generated                *
 *                                                               *
 *  Version: 2.7.1.                                              *
 *  Copyright (c) 2026 Matthew Allen                             *
 *                                                               *
 *  THIS FILE IS AUTO-GENERATED — DO NOT EDIT MANUALLY.          *
 *  Changes will be overwritten when regenerated.                *
 * ============================================================= */

package org.firstinspires.ftc.teamcode.autos.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.turtletracerlib.TurtleTracerReader;
import com.turtletracerlib.pathing.NamedCommands;
import com.turtletracerlib.pathing.ProgressTracker;
import java.io.IOException;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Call {@code Scheduler.reset();} in init(), start it with
 * {@code new ScoreOneStartDownPart2(follower, hardwareMap).command().schedule();}, and call
 * {@code follower.update();} and {@code Scheduler.execute();} every loop.
 */
public class ScoreOneStartDownPart2 {

  private final Follower follower;
  private final PoseFactory p = PoseFactory.degrees();
  private TurtleTracerReader pp;
  private ProgressTracker tracker;

  // Poses
  private Pose startPoint;
  private Pose point1;
  private Pose point1_line0_control1;
  private Pose point2;
  private Pose point3;
  private Pose point4;

  // Path chains
  private Path startPointTOpoint1;
  private Path point1TOpoint2;
  private Path point2TOpoint3;
  private Path point3TOpoint4;

  public ScoreOneStartDownPart2(final Follower follower, HardwareMap hw)
    throws IOException {
    this.follower = follower;

    pp = new TurtleTracerReader("ScoreOneStartDownPart2.turt", hw.appContext);
    pp.onEvent("extractorUp", NamedCommands.getCommand("extractorUp"))
      .onEvent("intakeOff", NamedCommands.getCommand("intakeOff"))
      .onEvent("extractorDown", NamedCommands.getCommand("extractorDown"))
      .onEvent("intakeOn", NamedCommands.getCommand("intakeOn"))
      .onEvent("fire", NamedCommands.getCommand("fire"));

    tracker = new ProgressTracker(follower, null);

    // Load poses
    startPoint = pp.get("startPoint");
    point1 = pp.get("point1");
    point1_line0_control1 = pp.get("point1_line0_control1");
    point2 = pp.get("point2");
    point3 = pp.get("point3");
    point4 = pp.get("point4");

    follower.setPose(startPoint);
  }

  public void buildPaths() {
    // Max speeds are set through Constants.foresightConfig (Pedro's "Modifying Constants").
    // If the build fails with "cannot find symbol ... foresightConfig", your Constants class needs a public static ForesightConfig foresightConfig that your Follower is built from.
    startPointTOpoint1 = curve(startPoint, p.of(60.000, 104.566, 0.0), point1)
      .heading(Interpolator.constant(Math.toRadians(-90)).reverse())
      .with(Constants.foresightConfig.maxVelocityConstraint.at(25.0));

    point1TOpoint2 = line(point1, point2).constant(Math.toRadians(90));

    point2TOpoint3 = line(point2, point3).constant(Math.toRadians(270));

    point3TOpoint4 = line(point3, point4).reverseTangent();
  }

  public Command command() {
    buildPaths();
    return Groups.sequential(
      Commands.instant(() -> {
        follower.hold(follower.pose().withHeading(1.571));
        follower.algorithm().reset();
        tracker.turn(1.571, "extractorDown", 0.000);
        tracker.registerEvent("intakeOn", 0.850);
      }),
      Groups.race(
        Commands.waitUntil(
          () ->
            Math.abs(
              com.pedropathing.utils.Angle.error(
                follower.pose().heading(),
                1.571
              )
            ) < 0.01
        ),
        Groups.sequential(
          Commands.waitUntil(() -> tracker.shouldTriggerEvent("extractorDown")),
          Commands.instant(() -> tracker.executeEvent("extractorDown")),
          Commands.waitUntil(() -> tracker.shouldTriggerEvent("intakeOn")),
          Commands.instant(() -> tracker.executeEvent("intakeOn")),
          Commands.waitUntil(
            () ->
              Math.abs(
                com.pedropathing.utils.Angle.error(
                  follower.pose().heading(),
                  1.571
                )
              ) < 0.01
          )
        )
      ),
      PedroCommands.follow(follower, startPointTOpoint1),
      Commands.waitMs(2000),
      Commands.instant(() -> {
        tracker.clearPathEvents();
        pp.registerLineEvents(tracker, 1, 0);
        tracker.setCurrentPath(point1TOpoint2);
      }),
      Groups.race(
        PedroCommands.follow(follower, point1TOpoint2),
        Commands.infinite(() -> tracker.update())
      ),
      PedroCommands.follow(follower, point2TOpoint3),
      Groups.race(
        Commands.waitMs(1000),
        Groups.sequential(
          Commands.waitMs(0),
          Commands.instant(() -> {
            tracker.registerEvent("fire", 0.000);
            tracker.executeEvent("fire");
          }),
          Commands.waitMs(1000)
        )
      ),
      Commands.instant(() -> {
        tracker.clearPathEvents();
        pp.registerLineEvents(tracker, 3, 0);
        tracker.setCurrentPath(point3TOpoint4);
      }),
      Groups.race(
        PedroCommands.follow(follower, point3TOpoint4),
        Commands.infinite(() -> tracker.update())
      ),
      Commands.instant(() -> {
        follower.hold(follower.pose().withHeading(0.000));
        follower.algorithm().reset();
      }),
      Commands.waitUntil(
        () ->
          Math.abs(
            com.pedropathing.utils.Angle.error(follower.pose().heading(), 0.000)
          ) < 0.01
      )
    );
  }
}
