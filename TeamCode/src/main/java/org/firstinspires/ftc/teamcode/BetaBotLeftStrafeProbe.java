package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BetaBot 35% Left Strafe Probe", group = "Diagnostics")
public class BetaBotLeftStrafeProbe extends BetaBotDriveCharacterization {
    @Override
    protected boolean leftProbeOnly() {
        return true;
    }
}
