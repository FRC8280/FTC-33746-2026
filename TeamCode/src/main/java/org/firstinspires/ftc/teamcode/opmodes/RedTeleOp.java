package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Alliance;

@TeleOp(name = "TeleOp Red", group = "Competition")
public class RedTeleOp extends MainTeleOp {
    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }
}
