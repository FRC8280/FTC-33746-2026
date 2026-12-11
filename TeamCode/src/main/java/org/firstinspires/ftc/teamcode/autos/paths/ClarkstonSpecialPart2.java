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
 * {@code new ClarkstonSpecialPart2(follower, hardwareMap).command().schedule();}, and call
 * {@code follower.update();} and {@code Scheduler.execute();} every loop.
 */
public class ClarkstonSpecialPart2 {

  private final Follower follower;
  private final PoseFactory p = PoseFactory.degrees();

  // Poses
  private Pose startPoint;
  private Pose point1;
  private Pose point1_line0_control1;
  private Pose point1_line0_control2;

  // Path chains
  private Path startPointTOpoint1;

  public ClarkstonSpecialPart2(final Follower follower, HardwareMap hw)
    throws IOException {
    this.follower = follower;

    TurtleTracerReader pp = new TurtleTracerReader(
      "ClarkstonSpecialPart2.turt",
      hw.appContext
    );

    // Load poses
    startPoint = pp.get("startPoint");
    point1 = pp.get("point1");
    point1_line0_control1 = pp.get("point1_line0_control1");
    point1_line0_control2 = pp.get("point1_line0_control2");

    follower.setPose(startPoint);
  }

  public void buildPaths() {
    startPointTOpoint1 = curve(
      startPoint,
      p.of(67.739, 127.552, 0.0),
      p.of(66.095, 99.919, 0.0),
      point1
    ).tangent();
  }

  public Command command() {
    buildPaths();
    return Groups.sequential(
      PedroCommands.follow(follower, startPointTOpoint1),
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
      Commands.waitMs(1000)
    );
  }
}
