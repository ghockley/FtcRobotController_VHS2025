package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.math.Pose;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

class TurnPositionHoldTest {
    private final PedroPathingMecanumDrive.TurnPositionHold hold =
            new PedroPathingMecanumDrive.TurnPositionHold();
    private final Pose start = new Pose(10, 20, 0);

    @Test
    void holdsInitialPositionThroughASettledTurn() {
        settle();

        assertSame(start, hold.update(start, true, true, 0.02));
        assertSame(start, hold.update(new Pose(11, 20, 0.1), true, false, 0.02));
        assertNull(hold.update(start, false, false, 0.02));
        assertFalse(hold.ready());
    }

    @Test
    void neverGrabsPositionMidTurnAfterCoasting() {
        settle();
        assertNull(hold.update(start, true, false, 0.02));
        for (int i = 0; i < 20; i++) {
            assertNull(hold.update(start, true, true, 0.02));
        }

        settle();
        assertSame(start, hold.update(start, true, true, 0.02));
    }

    @Test
    void interruptedDwellDoesNotCountTowardsReadiness() {
        hold.update(start, false, true, 0.05);
        hold.update(start, false, false, 0.02);
        for (int i = 0; i < 3; i++) {
            hold.update(start, false, true, 0.05);
        }

        assertFalse(hold.ready());
        assertNull(hold.update(start, true, true, 0.02));
    }

    @Test
    void releasingTheTriggerOrLosingOdometryClearsTheTarget() {
        settle();
        assertSame(start, hold.update(start, true, true, 0.02));
        hold.reset();
        assertNull(hold.update(start, true, true, 0.02));

        settle();
        assertSame(start, hold.update(start, true, true, 0.02));
        assertNull(hold.update(new Pose(Double.NaN, 20, 0), true, true, 0.02));
        assertNull(hold.update(start, true, true, 0.02));
    }

    private void settle() {
        for (int i = 0; i < 4; i++) {
            assertNull(hold.update(start, false, true, 0.05));
        }
        assertTrue(hold.ready());
    }
}
