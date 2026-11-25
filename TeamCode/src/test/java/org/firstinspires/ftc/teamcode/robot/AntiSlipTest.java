package org.firstinspires.ftc.teamcode.robot;

import org.junit.jupiter.api.Test;

import static org.firstinspires.ftc.teamcode.robot.PedroPathingMecanumDrive.ANTI_SLIP_SPIN_BACKOFF;
import static org.firstinspires.ftc.teamcode.robot.PedroPathingMecanumDrive.applyAntiSlip;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;

class AntiSlipTest {
    private static final double TOLERANCE = 1e-9;

    @Test
    void smallOrUnknownSlipLeavesTheCommandAlone() {
        double[] previous = {0.4, 0.0, 0.1};
        double[] next = {0.6, 0.1, 0.2};
        assertArrayEquals(next, applyAntiSlip(previous, next, 0.10), TOLERANCE);
        assertArrayEquals(next, applyAntiSlip(previous, next, -0.10), TOLERANCE);
        assertArrayEquals(next, applyAntiSlip(previous, next, Double.NaN), TOLERANCE);
    }

    @Test
    void wheelspinStopsAddingPowerAndEasesOff() {
        double[] out = applyAntiSlip(new double[]{0.5, 0.0, 0.2}, new double[]{0.7, 0.0, 0.3}, 0.40);
        double eased = 0.5 * ANTI_SLIP_SPIN_BACKOFF;
        assertArrayEquals(new double[]{eased, 0.0, 0.2 * ANTI_SLIP_SPIN_BACKOFF}, out, TOLERANCE);
    }

    @Test
    void wheelspinStillLetsTheDriverSlowDown() {
        double[] next = {0.2, 0.0, 0.0};
        assertArrayEquals(next, applyAntiSlip(new double[]{0.5, 0.0, 0.0}, next, 0.40), TOLERANCE);
    }

    @Test
    void skidHoldsTheCommandInsteadOfBrakingHarder() {
        double[] previous = {-0.5, 0.2, 0.1};
        double[] out = applyAntiSlip(previous, new double[]{-0.2, 0.1, 0.0}, -0.50);
        assertArrayEquals(previous, out, TOLERANCE);
    }

    @Test
    void skidStillLetsTheDriverSpeedBackUp() {
        double[] next = {0.8, 0.0, 0.3};
        assertArrayEquals(next, applyAntiSlip(new double[]{0.5, 0.0, 0.1}, next, -0.50), TOLERANCE);
    }
}
