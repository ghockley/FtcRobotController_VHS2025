package org.firstinspires.ftc.teamcode.robot;

import org.junit.jupiter.api.Test;

import static org.firstinspires.ftc.teamcode.robot.PedroPathingMecanumDrive.stickRampFraction;
import static org.junit.jupiter.api.Assertions.assertEquals;

class StickRampTest {
    private static final double TOLERANCE = 1e-9;

    @Test
    void usesSeparateRatesToBuildPowerAndReleaseIt() {
        assertEquals(0.125, stickRampFraction(0, 0, 1, 0, 0.05, 400, 200), TOLERANCE);
        assertEquals(0.25, stickRampFraction(1, 0, -1, 0, 0.05, 400, 200), TOLERANCE);
    }

    @Test
    void reversalSlowsToZeroBeforeAcceleratingTheOtherWay() {
        assertEquals(0.25, stickRampFraction(0.1, 0, -0.2, 0, 0.01, 400, 200), TOLERANCE);
        assertEquals(0.5, stickRampFraction(0.1, 0, -0.2, 0, 0.02, 400, 200), TOLERANCE);
        assertEquals(0.625, stickRampFraction(0.1, 0, -0.2, 0, 0.03, 400, 200), TOLERANCE);
    }

    @Test
    void solomonSetupMatchesHisTeleOpRates() {
        PedroPathingMecanumDrive.RampSetup solomon = PedroPathingMecanumDrive.RampSetup.SOLOMON;
        // His ACCEL 5.0/s: a quarter of full in 50 ms, full in 200 ms.
        assertEquals(0.25, stickRampFraction(0, 0, 1, 0, 0.05, solomon.upMs, solomon.downMs), TOLERANCE);
        assertEquals(1.0, stickRampFraction(0, 0, 1, 0, 0.20, solomon.upMs, solomon.downMs), TOLERANCE);
        // His DECEL 6.0/s: 0.3 of full in 50 ms (within 1 ms rounding), stopped in 167 ms.
        assertEquals(0.30, stickRampFraction(1, 0, -1, 0, 0.05, solomon.upMs, solomon.downMs), 0.002);
        assertEquals(1.0, stickRampFraction(1, 0, -1, 0, 0.167, solomon.upMs, solomon.downMs), TOLERANCE);
        // Normal is unchanged.
        assertEquals(400, PedroPathingMecanumDrive.RampSetup.NORMAL.upMs);
        assertEquals(200, PedroPathingMecanumDrive.RampSetup.NORMAL.downMs);
    }

    @Test
    void turningOneRampOffLeavesTheOtherRateActive() {
        assertEquals(1.0, stickRampFraction(1, 0, -1, 0, 0.01, 400, 0), TOLERANCE);
        assertEquals(0.025, stickRampFraction(0, 0, 1, 0, 0.01, 400, 0), TOLERANCE);
        assertEquals(1.0, stickRampFraction(0, 0, 1, 0, 0.01, 0, 200), TOLERANCE);
        assertEquals(0.05, stickRampFraction(1, 0, -1, 0, 0.01, 0, 200), TOLERANCE);
        assertEquals(1.0, stickRampFraction(1, 0, -2, 0, 0.01, 0, 0), TOLERANCE);
    }
}
