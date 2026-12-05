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
 * {@code new DoubleScoreOneSide(follower, hardwareMap).command().schedule();}, and call
 * {@code follower.update();} and {@code Scheduler.execute();} every loop.
 */
public class DoubleScoreOneSide {

  private final Follower follower;
  private final PoseFactory p = PoseFactory.degrees();
  private TurtleTracerReader pp;
  private ProgressTracker tracker;

  // Poses
  private Pose startPoint;
  private Pose DriveToIntake;
  private Pose DriveToIntake_line0_control1;
  private Pose point2;
  private Pose point3;
  private Pose point4;
  private Pose point4_line3_control1;

  // Path chains
  private Path startPointTODriveToIntake;
  private Path DriveToIntakeTOpoint2;
  private Path point2TOpoint3;
  private Path point3TOpoint4;

  public DoubleScoreOneSide(final Follower follower, HardwareMap hw)
    throws IOException {
    this.follower = follower;

    pp = new TurtleTracerReader("DoubleScoreOneSide.turt", hw.appContext);
    pp.onEvent("extractorDown", NamedCommands.getCommand("extractorDown"))
      .onEvent("intakeOn", NamedCommands.getCommand("intakeOn"))
      .onEvent("fire", NamedCommands.getCommand("fire"))
      .onEvent("extractorUp", NamedCommands.getCommand("extractorUp"))
      .onEvent("intakeOff", NamedCommands.getCommand("intakeOff"));

    tracker = new ProgressTracker(follower, null);

    // Load poses
    startPoint = pp.get("startPoint");
    DriveToIntake = pp.get("DriveToIntake");
    DriveToIntake_line0_control1 = pp.get("DriveToIntake_line0_control1");
    point2 = pp.get("point2");
    point3 = pp.get("point3");
    point4 = pp.get("point4");
    point4_line3_control1 = pp.get("point4_line3_control1");

    follower.setPose(startPoint);
  }

  public void buildPaths() {
    // Max speeds are set through Constants.foresightConfig (Pedro's "Modifying Constants").
    // If the build fails with "cannot find symbol ... foresightConfig", your Constants class needs a public static ForesightConfig foresightConfig that your Follower is built from.
    startPointTODriveToIntake = curve(
      startPoint,
      p.of(50.294, 49.706, 0.0),
      DriveToIntake
    ).linear(Math.toRadians(90), Math.toRadians(180));

    DriveToIntakeTOpoint2 = line(DriveToIntake, point2)
      .linear(Math.toRadians(180), Math.toRadians(180))
      .with(Constants.foresightConfig.maxVelocityConstraint.at(20.0));

    point2TOpoint3 = line(point2, point3).tangent();

    point3TOpoint4 = curve(
      point3,
      p.of(68.473, 97.924, 0.0),
      point4
    ).facingPoint(p.of(59.518, 79.859, 0.0));
  }

  public Command command() {
    buildPaths();
    return Groups.sequential(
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
        pp.registerLineEvents(tracker, 0, 0);
        tracker.setCurrentPath(startPointTODriveToIntake);
      }),
      Groups.race(
        PedroCommands.follow(follower, startPointTODriveToIntake),
        Commands.infinite(() -> tracker.update())
      ),
      Commands.waitMs(2700),
      PedroCommands.follow(follower, DriveToIntakeTOpoint2),
      Groups.race(
        Commands.waitMs(1500),
        Groups.sequential(
          Commands.waitMs(825),
          Commands.instant(() -> {
            tracker.registerEvent("extractorUp", 0.550);
            tracker.executeEvent("extractorUp");
          }),
          Commands.waitMs(45),
          Commands.instant(() -> {
            tracker.registerEvent("intakeOff", 0.580);
            tracker.executeEvent("intakeOff");
          }),
          Commands.waitMs(630)
        )
      ),
      PedroCommands.follow(follower, point2TOpoint3),
      PedroCommands.follow(follower, point3TOpoint4),
      Groups.race(
        Commands.waitMs(1000),
        Groups.sequential(
          Commands.waitMs(160),
          Commands.instant(() -> {
            tracker.registerEvent("fire", 0.160);
            tracker.executeEvent("fire");
          }),
          Commands.waitMs(840)
        )
      ),
      Commands.waitMs(5000)
    );
  }
}
