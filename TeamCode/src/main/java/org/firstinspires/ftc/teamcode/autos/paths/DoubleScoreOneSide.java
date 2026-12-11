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
  private Pose point5;
  private Pose point6;
  private Pose point6_line5_control1;
  private Pose point7;
  private Pose point8;
  private Pose point9;

  // Path chains
  private Path startPointTODriveToIntake;
  private Path DriveToIntakeTOpoint2;
  private Path point2TOpoint3;
  private Path point3TOpoint4;
  private Path point4TOpoint5;
  private Path point5TOpoint6;
  private Path point6TOpoint7;
  private Path point7TOpoint8;
  private Path point8TOpoint9;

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
    point5 = pp.get("point5");
    point6 = pp.get("point6");
    point6_line5_control1 = pp.get("point6_line5_control1");
    point7 = pp.get("point7");
    point8 = pp.get("point8");
    point9 = pp.get("point9");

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
      .with(Constants.foresightConfig.maxVelocityConstraint.at(30.0));

    point2TOpoint3 = line(point2, point3).tangent();

    point3TOpoint4 = curve(
      point3,
      p.of(68.473, 97.924, 0.0),
      point4
    ).facingPoint(p.of(59.518, 79.859, 0.0));

    point4TOpoint5 = line(point4, point5).tangent();

    point5TOpoint6 = curve(
      point5,
      p.of(46.500, 101.321, 0.0),
      point6
    ).facingPoint(p.of(48.191, 140.422, 0.0));

    point6TOpoint7 = line(point6, point7)
      .facingPoint(p.of(49.347, 141.115, 0.0))
      .with(Constants.foresightConfig.maxVelocityConstraint.at(20.0));

    point7TOpoint8 = line(point7, point8).facingPoint(
      p.of(59.055, 80.553, 0.0)
    );

    point8TOpoint9 = line(point8, point9).tangent();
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
        Commands.waitMs(500),
        Groups.sequential(
          Commands.waitMs(275),
          Commands.instant(() -> {
            tracker.registerEvent("extractorUp", 0.550);
            tracker.executeEvent("extractorUp");
          }),
          Commands.waitMs(130),
          Commands.instant(() -> {
            tracker.registerEvent("intakeOff", 0.810);
            tracker.executeEvent("intakeOff");
          }),
          Commands.waitMs(95)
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
      PedroCommands.follow(follower, point4TOpoint5),
      Groups.race(
        Commands.waitMs(500),
        Groups.sequential(
          Commands.waitMs(250),
          Commands.instant(() -> {
            tracker.registerEvent("extractorDown", 0.500);
            tracker.executeEvent("extractorDown");
          }),
          Commands.waitMs(250)
        )
      ),
      Commands.instant(() -> {
        tracker.clearPathEvents();
        pp.registerLineEvents(tracker, 5, 0);
        tracker.setCurrentPath(point5TOpoint6);
      }),
      Groups.race(
        PedroCommands.follow(follower, point5TOpoint6),
        Commands.infinite(() -> tracker.update())
      ),
      Commands.waitMs(2000),
      PedroCommands.follow(follower, point6TOpoint7),
      Groups.race(
        Commands.waitMs(1000),
        Groups.sequential(
          Commands.waitMs(700),
          Commands.instant(() -> {
            tracker.registerEvent("extractorUp", 0.700);
            tracker.executeEvent("extractorUp");
          }),
          Commands.waitMs(10),
          Commands.instant(() -> {
            tracker.registerEvent("intakeOff", 0.710);
            tracker.executeEvent("intakeOff");
          }),
          Commands.waitMs(290)
        )
      ),
      PedroCommands.follow(follower, point7TOpoint8),
      Groups.race(
        Commands.waitMs(1000),
        Groups.sequential(
          Commands.waitMs(500),
          Commands.instant(() -> {
            tracker.registerEvent("fire", 0.500);
            tracker.executeEvent("fire");
          }),
          Commands.waitMs(500)
        )
      ),
      PedroCommands.follow(follower, point8TOpoint9),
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
