package org.firstinspires.ftc.teamcode.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Mecanum drivetrain + goBILDA Pinpoint odometry, both owned by the Pedro {@link Follower}.
 *
 * Pedro drives the wheels with open-loop power and gets position from the Pinpoint, so the
 * drive motor encoders are not used for localization. They are still read here for telemetry,
 * which is handy for spotting a dead wheel or a loose encoder cable.
 */
@Configurable
public class DriveSubsystem implements Subsystem {
    /**
     * true = pushing the stick forward drives the robot in the "driver forward" direction,
     * whichever way the robot is facing. Driver forward is the way the robot faced at START,
     * unless TeleOp sets it from an Auto's recorded heading; the driver can re-set it
     * (see {@link #setDriverForward()}).
     */
    public static boolean FIELD_CENTRIC = true;

    // ---- Aim at the AprilTag (TeleOp, X / Square). Tune in Panels with the robot on the field.
    /** Turn power per degree off target. Raise until it turns briskly; lower if it overshoots and swings back. */
    public static double AIM_KP = 0.03;
    /** Usually 0. Add a little only if it stops just short of the target every time. */
    public static double AIM_KI = 0.0;
    /** Damping: turn power per degree/second of turning. Raise if it overshoots. */
    public static double AIM_KD = 0.003;
    /** Smallest turn power that actually turns the robot, added while it's outside the tolerance. */
    public static double AIM_MIN_POWER = 0.08;
    public static double AIM_MAX_POWER = 0.6;
    /** Done when the tag is within this many degrees of the crosshair. */
    public static double AIM_TOLERANCE_DEG = 1.0;
    /** Where the tag should end up, in degrees from the crosshair (if the camera isn't lined up with the shooter). */
    public static double AIM_OFFSET_DEG = 0.0;
    /** Camera readings only update the target while the robot turns slower than this (older frames lag behind). */
    public static double AIM_STILL_DEG_PER_SEC = 20;
    /** Loops in a row inside the tolerance before it counts as aimed. */
    public static int AIM_SETTLE_LOOPS = 3;
    public static double AIM_TIMEOUT_MS = 3000;
    /** Right stick pushed past this cancels the aim. */
    public static double AIM_ABORT_STICK = 0.2;
    /** 1 for a forward-facing camera. Set -1 if the robot turns away from the tag. */
    public static double AIM_CAMERA_SIGN = 1;

    // ---- Pollen shake (TeleOp dpad down, Auto "shakePollen"): rock forward and back in place.
    /** How far the robot rocks forward and back from where it started, in inches. 0 = the robot stays still. */
    public static double SHAKE_DRIVE_IN = 0.25;
    /**
     * Drive power for each stroke. The robot drives at this power until it is SHAKE_DRIVE_IN past the
     * start, then reverses. Raise it if the "Shake" swing on the Driver Station stays near 0; lower it
     * if the swing goes well past SHAKE_DRIVE_IN.
     */
    public static double SHAKE_DRIVE_POWER = 0.3;
    /** A stroke that hasn't reached SHAKE_DRIVE_IN in this long (blocked by a wall or a flower) reverses anyway. */
    public static double SHAKE_STROKE_TIMEOUT_MS = 400;
    /** Power per inch, to keep the robot from sliding sideways while rocking. */
    public static double SHAKE_STRAFE_KP = 0.25;
    /** Turn power per degree, to keep the heading where it started while rocking. */
    public static double SHAKE_HEADING_KP = 0.02;
    public static double SHAKE_MAX_CORRECTION = 0.3;

    private final Follower follower;
    private final DcMotorEx leftFront, rightFront, leftBack, rightBack;

    // Kept separate from the odometry heading so re-setting it never changes the robot's pose.
    private double driverForwardHeading = 0;
    // Diagnostics for field-centric problems: how forward was last set, and how often Options set it.
    private String driverForwardSource = "not set";
    private int driverForwardResets = 0;

    // Aim state. aimTagX == null means not aiming.
    private DoubleSupplier aimTagX = null;
    private BooleanSupplier aimAbort = null;
    private boolean aimHasTarget = false;
    private double aimTargetHeading, aimLastHeading, aimIntegral, aimErrorDeg;
    private long aimStartNanos, aimLastNanos;
    private int aimSettledLoops;
    private String aimStatus = "not used yet";

    // Shake state. shakeStart == null means not shaking.
    private Pose shakeStart = null;
    private boolean shakeWasHolding;
    private long shakeStrokeNanos;
    private int shakeDirection = 1;  // +1 = driving forward, -1 = driving back
    private double shakeMinIn, shakeMaxIn;
    private String shakeStatus = "not used yet";

    public DriveSubsystem(HardwareMap hardwareMap, Pose startPose) {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        leftFront = hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.frontLeftName.get());
        rightFront = hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.frontRightName.get());
        leftBack = hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.backLeftName.get());
        rightBack = hardwareMap.get(DcMotorEx.class, Constants.drivetrainConfig.backRightName.get());
    }

    /** Turtle Tracer exports and PedroCommands need the follower itself. */
    public Follower follower() {
        return follower;
    }

    public Pose pose() {
        return follower.pose();
    }

    /** The follower must update every loop, in TeleOp and in Auto. */
    @Override
    public void periodic() {
        if (isShaking()) follower.manual(shakePowers());
        follower.update();
    }

    @Override
    public void start() {
        driverForwardHeading = follower.pose().heading();
        driverForwardSource = "robot heading at START";
    }

    @Override
    public void stop() {
        shakeStart = null;
        follower.stop();
    }

    /** Set driver forward to a known field heading. Call after {@link #start()}. */
    public void setDriverForwardHeading(double radians) {
        driverForwardHeading = radians;
        driverForwardSource = "from Auto";
    }

    // ---------------------------------------------------------------- commands

    /** Default TeleOp command: runs until something else requires the drive. */
    public Command teleopDrive(DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier turn) {
        return infinite(() -> {
            // While shaking, the shake drives the robot (see periodic()) and the sticks are ignored.
            if (isShaking()) return;
            // While aiming, the PID loop turns the robot and the left stick still drives it.
            double turnPower = isAiming() ? aimTurnPower() : turn.getAsDouble();
            DrivePowers powers = new DrivePowers(forward.getAsDouble(), strafe.getAsDouble(), turnPower);
            if (FIELD_CENTRIC) {
                powers = ManualDrive.fieldCentric(powers, follower.pose().heading() - driverForwardHeading);
            }
            follower.manual(powers);
        })
                .requiring(this)
                .setEnd(endCondition -> follower.stop());
    }

    /** Follow a Pedro path. Finishes when the robot reaches the end of the path. */
    public Command follow(Path path) {
        return PedroCommands.follow(follower, path).requiring(this);
    }

    /**
     * Field-centric: press while the robot faces straight away from the driver.
     * Only the driving direction changes; the odometry pose is left alone.
     */
    public Command setDriverForward() {
        return instant(() -> {
            driverForwardHeading = follower.pose().heading();
            driverForwardSource = "Options";
            driverForwardResets++;
        });
    }

    /**
     * Start turning to face the AprilTag. Doesn't start if the tag isn't in view.
     *
     * @param tagX  where the tag is, in degrees from the crosshair (positive = right), NaN when not in view
     * @param abort true cancels the aim (the driver grabbed the right stick)
     */
    public Command aimAtTag(DoubleSupplier tagX, BooleanSupplier abort) {
        return instant(() -> {
            if (Double.isNaN(tagX.getAsDouble())) {
                aimStatus = "no tag in view";
                return;
            }
            aimTagX = tagX;
            aimAbort = abort;
            aimHasTarget = false;
            aimIntegral = 0;
            aimSettledLoops = 0;
            aimStartNanos = aimLastNanos = System.nanoTime();
            aimLastHeading = follower.pose().heading();
            aimStatus = "aiming";
        });
    }

    public boolean isAiming() {
        return aimTagX != null;
    }

    public void cancelAim() {
        if (isAiming()) endAim("cancelled");
    }

    private void endAim(String status) {
        aimTagX = null;
        aimAbort = null;
        aimStatus = status;
    }

    /**
     * One loop of the aim PID. The loop runs on the odometry heading, which updates every loop.
     * The camera sets the target heading (heading now minus the tag's angle), refreshed whenever
     * the robot is turning slowly enough for the frame to be current. Near the target it's
     * nearly still, so the last corrections come straight from the camera.
     */
    private double aimTurnPower() {
        if (aimAbort.getAsBoolean()) {
            endAim("cancelled by right stick");
            return 0;
        }
        long now = System.nanoTime();
        double dt = Math.max((now - aimLastNanos) / 1e9, 1e-3);
        double heading = follower.pose().heading();
        double rateDeg = Math.toDegrees(AngleUnit.normalizeRadians(heading - aimLastHeading)) / dt;
        aimLastNanos = now;
        aimLastHeading = heading;

        double tagX = aimTagX.getAsDouble();
        boolean still = Math.abs(rateDeg) < AIM_STILL_DEG_PER_SEC;
        if (!Double.isNaN(tagX) && (still || !aimHasTarget)) {
            // Tag to the right (positive) means turn clockwise, which lowers the Pedro heading.
            aimTargetHeading = heading - AIM_CAMERA_SIGN * Math.toRadians(tagX - AIM_OFFSET_DEG);
            aimHasTarget = true;
        }
        if (!aimHasTarget) {
            endAim("lost the tag");
            return 0;
        }

        aimErrorDeg = Math.toDegrees(AngleUnit.normalizeRadians(aimTargetHeading - heading));
        boolean tagCentered = Double.isNaN(tagX) || Math.abs(tagX - AIM_OFFSET_DEG) <= AIM_TOLERANCE_DEG;
        if (Math.abs(aimErrorDeg) <= AIM_TOLERANCE_DEG && still && tagCentered) {
            if (++aimSettledLoops >= AIM_SETTLE_LOOPS) {
                endAim(String.format("aimed (%.1f° off)", aimErrorDeg));
                return 0;
            }
        } else {
            aimSettledLoops = 0;
        }
        if ((now - aimStartNanos) / 1e6 > AIM_TIMEOUT_MS) {
            endAim(String.format("timed out (%.1f° off)", aimErrorDeg));
            return 0;
        }

        aimIntegral = Range.clip(aimIntegral + aimErrorDeg * dt, -20, 20);
        // Derivative on the measured turn rate, so a new camera target doesn't kick the output.
        double power = AIM_KP * aimErrorDeg + AIM_KI * aimIntegral - AIM_KD * rateDeg;
        if (Math.abs(aimErrorDeg) > AIM_TOLERANCE_DEG) power += Math.signum(aimErrorDeg) * AIM_MIN_POWER;
        return Range.clip(power, -AIM_MAX_POWER, AIM_MAX_POWER);
    }

    /**
     * Start rocking forward and back SHAKE_DRIVE_IN around where the robot is now, holding the
     * heading. Doesn't move the robot while it's following a path (the bar still shakes).
     */
    public void startShake() {
        if (SHAKE_DRIVE_IN <= 0) {
            shakeStatus = "SHAKE_DRIVE_IN is 0, robot stays still";
            return;
        }
        if (follower.isBusy() && !follower.holding() && !follower.manual()) {
            shakeStatus = "skipped, following a path";
            return;
        }
        cancelAim();
        shakeWasHolding = follower.holding();
        shakeStart = follower.pose();
        shakeStrokeNanos = System.nanoTime();
        shakeDirection = 1;
        shakeMinIn = shakeMaxIn = 0;
        shakeStatus = "shaking";
    }

    /** Stop rocking. In an Auto that was holding its pose, it goes back to holding the start spot. */
    public void stopShake() {
        if (!isShaking()) return;
        Pose start = shakeStart;
        shakeStart = null;
        shakeStatus = String.format("done, swung %.2f to %.2f in", shakeMinIn, shakeMaxIn);
        if (shakeWasHolding) {
            follower.hold(start);
        } else {
            follower.stop();
        }
    }

    public boolean isShaking() {
        return shakeStart != null;
    }

    /**
     * One loop of the shake. Drives at SHAKE_DRIVE_POWER along the starting heading and reverses once
     * the robot is SHAKE_DRIVE_IN past the start (or the stroke times out), so it always moves: a
     * fixed power doesn't fade out near the target the way P control does.
     */
    private DrivePowers shakePowers() {
        Pose pose = follower.pose();
        double h0 = shakeStart.heading();
        double dx = pose.x() - shakeStart.x(), dy = pose.y() - shakeStart.y();
        double forwardIn = dx * Math.cos(h0) + dy * Math.sin(h0);  // + = ahead of the start
        double leftIn = -dx * Math.sin(h0) + dy * Math.cos(h0);    // + = left of the start
        shakeMinIn = Math.min(shakeMinIn, forwardIn);
        shakeMaxIn = Math.max(shakeMaxIn, forwardIn);

        long now = System.nanoTime();
        boolean reachedEnd = shakeDirection * forwardIn >= SHAKE_DRIVE_IN;
        boolean timedOut = (now - shakeStrokeNanos) / 1e6 > SHAKE_STROKE_TIMEOUT_MS;
        if (reachedEnd || timedOut) {
            shakeDirection = -shakeDirection;
            shakeStrokeNanos = now;
        }

        double strafe = -SHAKE_STRAFE_KP * leftIn;
        double turn = SHAKE_HEADING_KP * Math.toDegrees(AngleUnit.normalizeRadians(h0 - pose.heading()));
        return new DrivePowers(
                shakeDirection * SHAKE_DRIVE_POWER,
                Range.clip(strafe, -SHAKE_MAX_CORRECTION, SHAKE_MAX_CORRECTION),
                Range.clip(turn, -SHAKE_MAX_CORRECTION, SHAKE_MAX_CORRECTION));
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Shake", isShaking()
                ? String.format("shaking, swing %.2f to %.2f in", shakeMinIn, shakeMaxIn) : shakeStatus);
        telemetry.addData("Aim", isAiming() ? String.format("aiming, %.1f° to go", aimErrorDeg) : aimStatus);
        Pose pose = follower.pose();
        // Field-centric check: with the robot facing straight away from the driver, "rotated by" should be
        // about 0. Turning the robot left (counterclockwise) by hand should raise the heading by the same amount.
        telemetry.addData("Field-centric", "%s  heading %.0f°  forward %.0f° (%s)  stick rotated by %.0f°  Options x%d",
                FIELD_CENTRIC ? "on" : "OFF",
                Math.toDegrees(pose.heading()), Math.toDegrees(driverForwardHeading), driverForwardSource,
                AngleUnit.normalizeDegrees(Math.toDegrees(pose.heading() - driverForwardHeading)),
                driverForwardResets);
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Wheel ticks", "LF %d  RF %d  LB %d  RB %d",
                leftFront.getCurrentPosition(), rightFront.getCurrentPosition(),
                leftBack.getCurrentPosition(), rightBack.getCurrentPosition());
    }
}
