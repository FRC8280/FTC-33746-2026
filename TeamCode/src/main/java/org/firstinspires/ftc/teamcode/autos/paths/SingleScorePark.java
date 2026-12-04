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
  private TurtleTracerReader pp;
  private ProgressTracker tracker;

  // Poses
  private Pose startPoint;
  private Pose DriveToIntake;
  private Pose DriveToIntake_line0_control1;
  private Pose point2;
  private Pose point3;
  private Pose point3_line2_control1;

  // Path chains
  private Path startPointTODriveToIntake;
  private Path DriveToIntakeTOpoint2;
  private Path point2TOpoint3;

  public SingleScorePark(final Follower follower, HardwareMap hw)
    throws IOException {
    this.follower = follower;

    pp = new TurtleTracerReader("SingleScorePark.turt", hw.appContext);
    pp.onEvent("extractorDown", NamedCommands.getCommand("extractorDown"))
      .onEvent("intakeOn", NamedCommands.getCommand("intakeOn"))
      .onEvent("intakeOff", NamedCommands.getCommand("intakeOff"))
      .onEvent("extractorUp", NamedCommands.getCommand("extractorUp"))
      .onEvent("fire", NamedCommands.getCommand("fire"));

    tracker = new ProgressTracker(follower, null);

    // Load poses
    startPoint = pp.get("startPoint");
    DriveToIntake = pp.get("DriveToIntake");
    DriveToIntake_line0_control1 = pp.get("DriveToIntake_line0_control1");
    point2 = pp.get("point2");
    point3 = pp.get("point3");
    point3_line2_control1 = pp.get("point3_line2_control1");

    follower.setPose(startPoint);
  }

  public void buildPaths() {
    startPointTODriveToIntake = curve(
      startPoint,
      p.of(50.294, 49.706, 0.0),
      DriveToIntake
    ).linear(Math.toRadians(90), Math.toRadians(180));

    DriveToIntakeTOpoint2 = line(DriveToIntake, point2).linear(
      Math.toRadians(180),
      Math.toRadians(180)
    );

    point2TOpoint3 = curve(
      point2,
      p.of(12.471, 81.529, 0.0),
      point3
    ).reverseTangent();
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
      Commands.waitMs(2000),
      Commands.instant(() -> {
        tracker.clearPathEvents();
        pp.registerLineEvents(tracker, 1, 0);
        tracker.setCurrentPath(DriveToIntakeTOpoint2);
      }),
      Groups.race(
        PedroCommands.follow(follower, DriveToIntakeTOpoint2),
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
