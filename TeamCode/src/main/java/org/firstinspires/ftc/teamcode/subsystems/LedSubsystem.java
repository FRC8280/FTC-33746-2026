package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.prism.Color;
import org.firstinspires.ftc.teamcode.prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.prism.GoBildaPrismDriver.LayerHeight;
import org.firstinspires.ftc.teamcode.prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * goBILDA Prism RGB LED driver (I²C), configured as "prism" with the
 * "goBILDA® Prism RGB LED Driver" device type.
 *
 * The driver files in the prism package are goBILDA's official FTC driver (MIT license),
 * copied from goBILDA-Official/FtcRobotController-Add-Prism.
 *
 * I²C writes are slow, so a new animation is only sent when the pattern changes.
 * If the Prism isn't in the robot configuration, this subsystem does nothing.
 */
@Configurable
public class LedSubsystem implements Subsystem {
    /** Robot Configuration name */
    public static final String PRISM = "prism";

    public static int BRIGHTNESS = 60;

    /** TAG_* are TeleOp only: no tag (yellow), tag in view (green), locked on (green hard blink). */
    public enum Pattern { OFF, ALLIANCE, INTAKING, EXTRACTOR_DOWN, FILTERING, FIRING, TAG_NONE, TAG_SEEN, TAG_LOCKED }

    /** "Locked on" green blink: one on/off cycle, in ms (on for half, off for half). */
    public static int TAG_LOCK_BLINK_MS = 250;

    private static final Color K9_ORANGE = new Color(255, 80, 0);

    private final GoBildaPrismDriver prism;
    private Alliance alliance;
    private Pattern current = null;

    public LedSubsystem(HardwareMap hardwareMap, Alliance alliance) {
        this.prism = hardwareMap.tryGet(GoBildaPrismDriver.class, PRISM);
        this.alliance = alliance;
    }

    /** Forget the current pattern so the next {@link #show} sends the new color. */
    public void setAlliance(Alliance alliance) {
        if (alliance == this.alliance) return;
        this.alliance = alliance;
        current = null;
    }

    public void show(Pattern pattern) {
        if (prism == null || pattern == current) return;
        current = pattern;
        if (pattern == Pattern.OFF) {
            prism.clearAllAnimations();
            return;
        }
        PrismAnimations.AnimationBase animation = animationFor(pattern);
        animation.setBrightness(BRIGHTNESS);
        prism.insertAndUpdateAnimation(LayerHeight.LAYER_0, animation);
    }

    private PrismAnimations.AnimationBase animationFor(Pattern pattern) {
        switch (pattern) {
            case INTAKING:
                return new PrismAnimations.Pulse(Color.GREEN, Color.TRANSPARENT, 600);
            case EXTRACTOR_DOWN:
                return new PrismAnimations.Solid(Color.YELLOW);
            case FILTERING:
                return new PrismAnimations.Solid(Color.PURPLE);
            case FIRING:
                // On-time must be shorter than the cycle, or the Prism shows it solid.
                return new PrismAnimations.Blink(K9_ORANGE, Color.TRANSPARENT, 200, 100);
            case TAG_NONE:
                return new PrismAnimations.Solid(Color.YELLOW);
            case TAG_SEEN:
                return new PrismAnimations.Solid(Color.GREEN);
            case TAG_LOCKED:
                return new PrismAnimations.Blink(Color.GREEN, Color.TRANSPARENT, TAG_LOCK_BLINK_MS, TAG_LOCK_BLINK_MS / 2);
            case ALLIANCE:
            default:
                return new PrismAnimations.Solid(alliance == Alliance.RED ? Color.RED : Color.BLUE);
        }
    }

    @Override
    public void start() {
        show(Pattern.ALLIANCE);
    }

    @Override
    public void stop() {
        show(Pattern.OFF);
    }

    @Override
    public void telemetry(Telemetry telemetry) {
        telemetry.addData("LEDs", prism == null ? "no Prism configured" : String.valueOf(current));
    }
}
