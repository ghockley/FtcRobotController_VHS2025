package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.PedroPathingMecanumDrive;

/**
 * Our TeleOp with the drive ramps from Solomon's One Controller TeleOp: stopped to full in 200 ms,
 * full to stopped in 167 ms. Everything else (controls, anti-slip, X/Y hold) is the normal TeleOp.
 */
@TeleOp(name = "TeleOp (Solomon ramps)", group = "Iterative Opmode")
public class SolomonRampsTeleOp extends MecanumDriveTeleOp {
    @Override
    protected PedroPathingMecanumDrive.RampSetup rampSetup() {
        return PedroPathingMecanumDrive.RampSetup.SOLOMON;
    }
}
