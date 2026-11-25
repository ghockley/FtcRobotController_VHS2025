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
    void turningOneRampOffLeavesTheOtherRateActive() {
        assertEquals(1.0, stickRampFraction(1, 0, -1, 0, 0.01, 400, 0), TOLERANCE);
        assertEquals(0.025, stickRampFraction(0, 0, 1, 0, 0.01, 400, 0), TOLERANCE);
        assertEquals(1.0, stickRampFraction(0, 0, 1, 0, 0.01, 0, 200), TOLERANCE);
        assertEquals(0.05, stickRampFraction(1, 0, -1, 0, 0.01, 0, 200), TOLERANCE);
        assertEquals(1.0, stickRampFraction(1, 0, -2, 0, 0.01, 0, 0), TOLERANCE);
    }
}
