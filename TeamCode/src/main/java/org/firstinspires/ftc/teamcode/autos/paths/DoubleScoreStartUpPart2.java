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
import java.io.IOException;

/**
 * Call {@code Scheduler.reset();} in init(), start it with
 * {@code new DoubleScoreStartUpPart2(follower, hardwareMap).command().schedule();}, and call
 * {@code follower.update();} and {@code Scheduler.execute();} every loop.
 */
public class DoubleScoreStartUpPart2 {

  private final Follower follower;
  private final PoseFactory p = PoseFactory.degrees();

  // Poses
  private Pose startPoint;
  private Pose point1;
  private Pose point1_line0_control1;
  private Pose point2;
  private Pose point2_line1_control1;
  private Pose point3;
  private Pose point3_line2_control1;

  // Path chains
  private Path startPointTOpoint1;
  private Path point1TOpoint2;
  private Path point2TOpoint3;

  public DoubleScoreStartUpPart2(final Follower follower, HardwareMap hw)
    throws IOException {
    this.follower = follower;

    TurtleTracerReader pp = new TurtleTracerReader(
      "DoubleScoreStartUpPart2.turt",
      hw.appContext
    );

    // Load poses
    startPoint = pp.get("startPoint");
    point1 = pp.get("point1");
    point1_line0_control1 = pp.get("point1_line0_control1");
    point2 = pp.get("point2");
    point2_line1_control1 = pp.get("point2_line1_control1");
    point3 = pp.get("point3");
    point3_line2_control1 = pp.get("point3_line2_control1");

    follower.setPose(startPoint);
  }

  public void buildPaths() {
    startPointTOpoint1 = curve(
      startPoint,
      p.of(8.096, 34.176, 0.0),
      point1
    ).tangent();

    point1TOpoint2 = curve(point1, p.of(63.236, 11.156, 0.0), point2).tangent();

    point2TOpoint3 = curve(point2, p.of(10.000, 39.844, 0.0), point3).tangent();
  }

  public Command command() {
    buildPaths();
    return Groups.sequential(
      Commands.waitMs(100),
      PedroCommands.follow(follower, startPointTOpoint1),
      PedroCommands.follow(follower, point1TOpoint2),
      PedroCommands.follow(follower, point2TOpoint3)
    );
  }
}
