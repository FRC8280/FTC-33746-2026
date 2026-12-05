package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Shoot only if the partner tips the HIVE; if they miss, go take the shot ourselves.
 *   1. Drive to the waiting spot, facing the HIVE.
 *   2. Wait up to WAIT_FOR_TIP_MS for one of our alliance's HIVE tags to come into view
 *      (the tags are under the CELLs, so they only show once a CELL tips toward us).
 *   3a. Tag seen: fire from where we are.
 *   3b. No tag in time: drive to the close spot and fire from there.
 *   4. Park.
 * The poses are PLACEHOLDERS. Swap the paths for your own, or replace each robot.drive.follow(...)
 * with a Turtle Tracer export's command() (one .turt per leg: to the waiting spot, to the close spot,
 * to park). The wait-and-choose step is {@link org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem#waitForTag}.
 */
@Configurable
@Autonomous(name = "Partner Tip (Sample)", group = "Samples", preselectTeleOp = "TeleOp")
@Disabled

public class PartnerTipAuto extends TurtleTracerAuto {
    /** How long to wait for the partner to tip the HIVE before going ourselves. */
    public static double WAIT_FOR_TIP_MS = 5000;

    private final PoseFactory p = PoseFactory.degrees();

    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Command routine(Robot robot) {
        Pose start = p.of(56, 8, 90);
        Pose waitSpot = p.of(60, 60, 120);   // far shot, Limelight facing the HIVE
        Pose closeSpot = p.of(48, 96, 135);  // where we go if the partner misses
        Pose park = p.of(38, 33, 90);
        robot.drive.follower().setPose(start);

        Path toWaitSpot = line(start, waitSpot).linear(start.heading(), waitSpot.heading());
        Path toCloseSpot = line(waitSpot, closeSpot).linear(waitSpot.heading(), closeSpot.heading());
        Path parkFromWait = line(waitSpot, park).linear(waitSpot.heading(), park.heading());
        Path parkFromClose = line(closeSpot, park).linear(closeSpot.heading(), park.heading());

        return sequential(
                robot.drive.follow(toWaitSpot),
                robot.vision.waitForTag(WAIT_FOR_TIP_MS,
                        // Partner tipped it: shoot from here, then park.
                        sequential(
                                robot.shooter.fire(),
                                robot.drive.follow(parkFromWait)),
                        // Partner missed: drive over, shoot, then park.
                        sequential(
                                robot.drive.follow(toCloseSpot),
                                robot.shooter.fire(),
                                robot.drive.follow(parkFromClose))));
    }
}
