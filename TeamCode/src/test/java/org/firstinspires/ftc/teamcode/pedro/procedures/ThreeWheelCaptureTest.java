package org.firstinspires.ftc.teamcode.pedro.procedures;

import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ThreeWheelCaptureTest {
    private final ThreeWheelCapture capture = new ThreeWheelCapture(
            "2026-plan-a", List.of("frontLeft", "frontRight", "backLeft"), 48, 5.71, 7.19);

    @Test
    void interruptedStrafeLeavesBothAcceptedForwardPushesReadyToResume() {
        ResolutionMeasurement left = new ResolutionMeasurement(510.85, -1, -24521, 71);
        ResolutionMeasurement right = new ResolutionMeasurement(509.67, -1, -24464, 387);
        capture.savePush(ThreeWheelCapture.Push.LEFT, left);
        capture.savePush(ThreeWheelCapture.Push.RIGHT, right);

        assertTrue(capture.canResume("2026-plan-a"));
        assertFalse(capture.canResume("2026 new"));
        assertSame(left, capture.push(ThreeWheelCapture.Push.LEFT));
        assertSame(right, capture.push(ThreeWheelCapture.Push.RIGHT));
        assertNull(capture.push(ThreeWheelCapture.Push.STRAFE));
        assertTrue(capture.summary().contains("-24521 ticks"));
        assertTrue(capture.summary().contains("-24464 ticks"));
    }

    @Test
    void retakingStrafeClearsDependentRotationsAndKeepsBothForwardPushes() {
        ResolutionMeasurement forward = new ResolutionMeasurement(510, -1, -24480, 0);
        capture.savePush(ThreeWheelCapture.Push.LEFT, forward);
        capture.savePush(ThreeWheelCapture.Push.RIGHT, forward);
        capture.savePush(ThreeWheelCapture.Push.STRAFE, new ResolutionMeasurement(512, 1, 24576, 120));
        capture.leftOffsets = List.of(2.7, -7.2);
        capture.rightOffsets = List.of(-3.0, -7.2);
        capture.turn = 0.00198;

        capture.repeatPush(ThreeWheelCapture.Push.STRAFE);

        assertSame(forward, capture.push(ThreeWheelCapture.Push.LEFT));
        assertSame(forward, capture.push(ThreeWheelCapture.Push.RIGHT));
        assertNull(capture.push(ThreeWheelCapture.Push.STRAFE));
        assertNull(capture.leftOffsets);
        assertNull(capture.rightOffsets);
        assertNull(capture.turn);
    }
}
