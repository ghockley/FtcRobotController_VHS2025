package org.firstinspires.ftc.teamcode.robot;

import org.junit.jupiter.api.Test;

import static org.firstinspires.ftc.teamcode.robot.PedroPathingMecanumDrive.ANTI_SLIP_SKID_RELEASE;
import static org.firstinspires.ftc.teamcode.robot.PedroPathingMecanumDrive.ANTI_SLIP_SPIN_BACKOFF;
import static org.firstinspires.ftc.teamcode.robot.PedroPathingMecanumDrive.applyAntiSlip;
import static org.firstinspires.ftc.teamcode.robot.PedroPathingMecanumDrive.slipping;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class AntiSlipTest {
    private static final double TOLERANCE = 1e-9;
    private static final double[] STILL = {0, 0, 0};
    private static final double[] FORWARD_40 = {40, 0, 0};

    @Test
    void slipMustBeBigInPercentAndInInchesPerSecond() {
        assertFalse(slipping(0.20, 5.0));     // near standstill: big % but tiny speed
        assertFalse(slipping(0.10, 20.0));    // fast: big speed but small %
        assertTrue(slipping(0.20, 7.0));
        assertTrue(slipping(-0.60, -25.0));
        assertFalse(slipping(Double.NaN, 30.0));
    }

    @Test
    void reversingWhileSkiddingLetsGoOfTheReverseCommand() {
        // 12:44:01 log: rolling forward at 40 in/s, stick full back, wheels already turning backward.
        double[] out = applyAntiSlip(new double[]{-0.19, 0, 0}, new double[]{-0.27, 0, 0}, -0.66, FORWARD_40);
        assertArrayEquals(new double[]{-0.19 + ANTI_SLIP_SKID_RELEASE, 0, 0}, out, TOLERANCE);
    }

    @Test
    void skidWhileStillDrivingForwardHoldsTheCommand() {
        double[] out = applyAntiSlip(new double[]{0.3, 0, 0}, new double[]{0.2, 0, 0}, -0.40, FORWARD_40);
        assertArrayEquals(new double[]{0.3, 0, 0}, out, TOLERANCE);
    }

    @Test
    void wheelspinOnLaunchEasesOffAlongTheCommand() {
        double[] out = applyAntiSlip(new double[]{0.5, 0, 0}, new double[]{0.7, 0, 0}, 0.40, STILL);
        assertArrayEquals(new double[]{0.5 * ANTI_SLIP_SPIN_BACKOFF, 0, 0}, out, TOLERANCE);
    }

    @Test
    void wheelspinStillLetsTheDriverSlowDown() {
        double[] next = {0.2, 0, 0};
        assertArrayEquals(next, applyAntiSlip(new double[]{0.5, 0, 0}, next, 0.40, FORWARD_40), TOLERANCE);
    }

    @Test
    void onlyThePartAlongTheMotionIsLimited() {
        double[] out = applyAntiSlip(new double[]{0.5, 0.3, 0}, new double[]{0.6, 0.4, 0}, 0.40, FORWARD_40);
        assertArrayEquals(new double[]{0.5 * ANTI_SLIP_SPIN_BACKOFF, 0.4, 0}, out, TOLERANCE);
    }

    @Test
    void turningWheelspinEasesTheTurn() {
        double[] out = applyAntiSlip(new double[]{0, 0, 0.4}, new double[]{0, 0, 0.5}, 0.40, new double[]{0, 0, 1.0});
        assertArrayEquals(new double[]{0, 0, 0.4 * ANTI_SLIP_SPIN_BACKOFF}, out, TOLERANCE);
    }
}
