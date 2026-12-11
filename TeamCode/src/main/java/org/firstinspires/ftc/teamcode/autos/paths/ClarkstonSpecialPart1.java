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
 * {@code new ClarkstonSpecialPart1(follower, hardwareMap).command().schedule();}, and call
 * {@code follower.update();} and {@code Scheduler.execute();} every loop.
 */
public class ClarkstonSpecialPart1 {

  private final Follower follower;
  private final PoseFactory p = PoseFactory.degrees();

  // Poses
  private Pose startPoint;
  private Pose point1;
  private Pose point2;
  private Pose point2_line1_control1;

  // Path chains
  private Path startPointTOpoint1;

  public ClarkstonSpecialPart1(final Follower follower, HardwareMap hw)
    throws IOException {
    this.follower = follower;

    TurtleTracerReader pp = new TurtleTracerReader(
      "ClarkstonSpecialPart1.turt",
      hw.appContext
    );

    // Load poses
    startPoint = pp.get("startPoint");
    point1 = pp.get("point1");
    point2 = pp.get("point2");
    point2_line1_control1 = pp.get("point2_line1_control1");

    follower.setPose(startPoint);
  }

  public void buildPaths() {
    startPointTOpoint1 = path(
      line(startPoint, point1).tangent(),
      curve(point1, p.of(37.663, 23.443, 0.0), point2).facingPoint(
        p.of(59.749, 54.432, 0.0)
      )
    );
  }

  public Command command() {
    buildPaths();
    return Groups.sequential(
      Commands.waitMs(9000),
      PedroCommands.follow(follower, startPointTOpoint1)
    );
  }
}
