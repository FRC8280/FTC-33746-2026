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
 * {@code new DoubleScoreStartUp25Part2(follower, hardwareMap).command().schedule();}, and call
 * {@code follower.update();} and {@code Scheduler.execute();} every loop.
 */
public class DoubleScoreStartUp25Part2 {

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
  private Pose point4_line3_control1;
  private Pose point5;
  private Pose point5_line4_control1;

  // Path chains
  private Path startPointTOpoint1;
  private Path point1TOpoint2;
  private Path point2TOpoint3;
  private Path point3TOpoint4;
  private Path point4TOpoint5;

  public DoubleScoreStartUp25Part2(final Follower follower, HardwareMap hw)
    throws IOException {
    this.follower = follower;

    pp = new TurtleTracerReader("DoubleScoreStartUp25Part2.turt", hw.appContext);
    pp.onEvent("extractorDown", NamedCommands.getCommand("extractorDown"))
      .onEvent("intakeOn", NamedCommands.getCommand("intakeOn"))
      .onEvent("extractorUp", NamedCommands.getCommand("extractorUp"))
      .onEvent("intakeOff", NamedCommands.getCommand("intakeOff"))
      .onEvent("fire", NamedCommands.getCommand("fire"));

    tracker = new ProgressTracker(follower, null);

    // Load poses
    startPoint = pp.get("startPoint");
    point1 = pp.get("point1");
    point1_line0_control1 = pp.get("point1_line0_control1");
    point2 = pp.get("point2");
    point3 = pp.get("point3");
    point4 = pp.get("point4");
    point4_line3_control1 = pp.get("point4_line3_control1");
    point5 = pp.get("point5");
    point5_line4_control1 = pp.get("point5_line4_control1");

    follower.setPose(startPoint);
  }

  public void buildPaths() {
    startPointTOpoint1 = curve(
      startPoint,
      p.of(12.488, 33.483, 0.0),
      point1
    ).tangent();

    point1TOpoint2 = line(point1, point2).constant(Math.toRadians(270));

    point2TOpoint3 = line(point2, point3).constant(Math.toRadians(270));

    point3TOpoint4 = curve(point3, p.of(57.920, 10.231, 0.0), point4).tangent();

    point4TOpoint5 = curve(point4, p.of(10.000, 39.844, 0.0), point5).tangent();
  }

  public Command command() {
    buildPaths();
    return Groups.sequential(
      Commands.waitMs(100),
      Commands.instant(() -> {
        tracker.clearPathEvents();
        pp.registerLineEvents(tracker, 0, 0);
        tracker.setCurrentPath(startPointTOpoint1);
      }),
      Groups.race(
        PedroCommands.follow(follower, startPointTOpoint1),
        Commands.infinite(() -> tracker.update())
      ),
      PedroCommands.follow(follower, point1TOpoint2),
      Commands.waitMs(2000),
      Commands.instant(() -> {
        tracker.clearPathEvents();
        pp.registerLineEvents(tracker, 2, 0);
        tracker.setCurrentPath(point2TOpoint3);
      }),
      Groups.race(
        PedroCommands.follow(follower, point2TOpoint3),
        Commands.infinite(() -> tracker.update())
      ),
      PedroCommands.follow(follower, point3TOpoint4),
      Commands.instant(() -> {
        follower.hold(follower.pose().withHeading(1.571));
        follower.algorithm().reset();
      }),
      Commands.waitUntil(
        () ->
          Math.abs(
            com.pedropathing.utils.Angle.error(follower.pose().heading(), 1.571)
          ) < 0.01
      ),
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
      Commands.instant(() -> {
        tracker.clearPathEvents();
        pp.registerLineEvents(tracker, 4, 0);
        tracker.setCurrentPath(point4TOpoint5);
      }),
      Groups.race(
        PedroCommands.follow(follower, point4TOpoint5),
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
      ),
      Commands.waitMs(500)
    );
  }
}
