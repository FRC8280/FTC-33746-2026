package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.LedSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LedSubsystem.Pattern;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Step 2c: shows each LED pattern the robot uses, one at a time. Nothing moves.
 *
 *   Dpad right / left    next / previous pattern
 *   X                    alliance color blue,  B  alliance color red
 *
 * If nothing lights up, check the Prism is configured as "prism" with the
 * "goBILDA® Prism RGB LED Driver" type, and that the strips are powered.
 */
@TeleOp(name = "2c. LED Test", group = "Test")
public class LedTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Alliance alliance = Alliance.BLUE;
        LedSubsystem leds = new LedSubsystem(hardwareMap, alliance);
        Pattern[] patterns = Pattern.values();
        int index = 0;
        boolean lastRight = false, lastLeft = false;

        telemetry.addLine("Press START, then dpad right / left to step through the patterns.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_right && !lastRight) index = (index + 1) % patterns.length;
            if (gamepad1.dpad_left && !lastLeft) index = (index + patterns.length - 1) % patterns.length;
            lastRight = gamepad1.dpad_right;
            lastLeft = gamepad1.dpad_left;

            Alliance wanted = gamepad1.x ? Alliance.BLUE : gamepad1.b ? Alliance.RED : alliance;
            if (wanted != alliance) {
                // The alliance color is fixed per LedSubsystem, so make a new one to switch it.
                alliance = wanted;
                leds = new LedSubsystem(hardwareMap, alliance);
            }

            leds.show(patterns[index]);
            telemetry.addData("Pattern", "%s  (%d of %d)", patterns[index], index + 1, patterns.length);
            telemetry.addData("Alliance color", alliance);
            leds.telemetry(telemetry);
            telemetry.update();
        }
        leds.stop();
    }
}
