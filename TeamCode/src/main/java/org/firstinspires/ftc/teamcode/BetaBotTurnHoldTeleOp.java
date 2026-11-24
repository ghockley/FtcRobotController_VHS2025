package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "BetaBot X/Y Hold Test", group = "Diagnostics")
public class BetaBotTurnHoldTeleOp extends MecanumDriveTeleOp {
    @Override
    protected boolean enableTurnPositionHold() {
        return true;
    }
}
