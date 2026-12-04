package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.globals.Alliance;

@TeleOp(name = "TeleOp LM3_BLUE")
public class TeleOp_LM3_BLUE extends TeleOp_LM3 {
    @Override
    protected Alliance getAlliance() { return Alliance.BLUE; }
}