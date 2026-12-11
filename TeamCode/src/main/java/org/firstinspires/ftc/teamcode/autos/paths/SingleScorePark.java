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

/**
 * Call {@code Scheduler.reset();} in init(), start it with
 * {@code new SingleScorePark(follower, hardwareMap).command().schedule();}, and call
 * {@code follower.update();} and {@code Scheduler.execute();} every loop.
 */
public class SingleScorePark {

  private final Follower follower;
  private final PoseFactory p = PoseFactory.degrees();
  private ProgressTracker tracker;

  // Poses
  private Pose startPoint;
  private Pose point1;
  private Pose point2;
  private Pose point2_line1_control1;

  // Path chains
  private Path startPointTOpoint1;
  private Path point1TOpoint2;

  public SingleScorePark(final Follower follower, HardwareMap hw)
    throws IOException {
    this.follower = follower;

    TurtleTracerReader pp = new TurtleTracerReader(
      "SingleScorePark.turt",
      hw.appContext
    );
    pp.onEvent("fire", NamedCommands.getCommand("fire"));

    tracker = new ProgressTracker(follower, null);

    // Load poses
    startPoint = pp.get("startPoint");
    point1 = pp.get("point1");
    point2 = pp.get("point2");
    point2_line1_control1 = pp.get("point2_line1_control1");

    follower.setPose(startPoint);
  }

  public void buildPaths() {
    startPointTOpoint1 = line(startPoint, point1).tangent();

    point1TOpoint2 = curve(point1, p.of(9.618, 35.759, 0.0), point2).tangent();
  }

  public Command command() {
    buildPaths();
    return Groups.sequential(
      PedroCommands.follow(follower, startPointTOpoint1),
      Groups.race(
        Commands.waitMs(500),
        Groups.sequential(
          Commands.waitMs(0),
          Commands.instant(() -> {
            tracker.registerEvent("fire", 0.000);
            tracker.executeEvent("fire");
          }),
          Commands.waitMs(500)
        )
      ),
      PedroCommands.follow(follower, point1TOpoint2),
      Commands.instant(() -> {
        follower.hold(follower.pose().withHeading(0.000));
        follower.algorithm().reset();
      }),
      Commands.waitUntil(
        () ->
          Math.abs(
            com.pedropathing.utils.Angle.error(follower.pose().heading(), 0.000)
          ) < 0.01
      ),
      Commands.waitMs(2000)
    );
  }
}
