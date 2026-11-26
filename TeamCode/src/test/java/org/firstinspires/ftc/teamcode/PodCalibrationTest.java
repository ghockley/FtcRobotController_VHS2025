package org.firstinspires.ftc.teamcode;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class PodCalibrationTest {

    /** A simulated BetaBot: left/right pods reversed, 521 forward ticks/in, 505 strafe ticks/in. */
    @Test
    void recoversBetaBotLikeGeometryFromThreePushes() {
        PodCalibrationOpMode.Calibration cal = new PodCalibrationOpMode.Calibration();
        double fwdTpi = 521.0;
        double strTpi = 505.0;
        double leftY = 2.724, rightY = -2.988, strafeX = -7.185;

        // Forward 48 in: both forward pods count down (REVERSE), strafe pod barely moves.
        cal.saveForward(Math.round(-48 * fwdTpi), Math.round(-48 * fwdTpi), 12, 48);
        // Left 48 in: strafe pod counts up (FORWARD).
        cal.saveStrafe(5, -3, Math.round(48 * strTpi), 48);
        // One turn counterclockwise: corrected travel -y*2pi (forward pods) and x*2pi (strafe pod).
        double theta = 2 * Math.PI;
        long l = Math.round(-leftY * theta * fwdTpi * -1);   // raw = corrected * direction(-1)
        long r = Math.round(-rightY * theta * fwdTpi * -1);
        long s = Math.round(strafeX * theta * strTpi);
        cal.saveTurn(l, r, s, 1);

        assertEquals(-1.0, cal.leftDirection);
        assertEquals(-1.0, cal.rightDirection);
        assertEquals(1.0, cal.strafeDirection);
        assertEquals(1.0 / fwdTpi, cal.forwardTicksToInches(), 1e-6);
        assertEquals(1.0 / strTpi, cal.strafeTicksToInches(), 1e-6);
        assertEquals(leftY, cal.leftPodY, 0.01);
        assertEquals(rightY, cal.rightPodY, 0.01);
        assertEquals(strafeX, cal.strafePodX, 0.01);
        assertTrue(cal.summary().contains("strafeX -7.18") || cal.summary().contains("strafeX -7.19"));
    }

    @Test
    void turnFirstStillGivesOffsetsOnceForwardAndStrafeAreDone() {
        PodCalibrationOpMode.Calibration cal = new PodCalibrationOpMode.Calibration();
        double theta = 2 * Math.PI;
        cal.saveTurn(Math.round(2.724 * theta * 521), Math.round(-2.988 * theta * 521), Math.round(-7.185 * theta * 505), 1);
        assertTrue(Double.isNaN(cal.strafePodX));
        cal.saveForward(Math.round(-48 * 521.0), Math.round(-48 * 521.0), 0, 48);
        cal.saveStrafe(0, 0, Math.round(48 * 505.0), 48);
        assertEquals(2.724, cal.leftPodY, 0.01);
        assertEquals(-2.988, cal.rightPodY, 0.01);
        assertEquals(-7.185, cal.strafePodX, 0.01);
    }

    @Test
    void refusesStepsThatReadZeroOrComeOutOfOrder() {
        PodCalibrationOpMode.Calibration cal = new PodCalibrationOpMode.Calibration();
        assertTrue(cal.saveStrafe(100, 100, 0, 48).startsWith("STRAFE not saved"));
        assertTrue(cal.saveTurn(0, 0, 0, 1).startsWith("TURN not saved"));
        assertTrue(cal.saveForward(0, 500, 0, 48).startsWith("FORWARD not saved"));
    }
}
