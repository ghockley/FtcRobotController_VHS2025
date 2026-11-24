package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Set;

@TeleOp(name = "BetaBot Minimal Telemetry Test", group = "Diagnostics")
public class BetaBotMinimalTelemetryTeleOp extends MecanumDriveTeleOp {
    @Override
    public void start() {
        super.start();
        // Keep the regular TeleOp loop and full Panels feed. Change only the handheld rows.
        telemetryMirror.setDriverStationKeys(Set.of());
        telemetry.addData("Status", "TeleOp running").setRetained(true);
    }
}
