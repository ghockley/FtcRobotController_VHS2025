package org.firstinspires.ftc.teamcode.robot;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

/** Robots are recognized by their Control Hub first, then by the configuration file name. */
class RobotIdTest {
    @Test
    void controlHubIdentifiesTheRobotWhateverTheConfigIsCalled() {
        // AlphaBot's configuration is "2026" (not "2026 new"): its hub still identifies it.
        assertEquals(RobotBase.RobotId.ALPHABOT, RobotBase.robotIdFor("8a4264b868a81765", "2026"));
        assertEquals(RobotBase.RobotId.BETABOT, RobotBase.robotIdFor("5251872430C05B74", "anything"));
    }

    @Test
    void unknownHubFallsBackToTheConfigName() {
        assertEquals(RobotBase.RobotId.BETABOT, RobotBase.robotIdFor(null, "2026-plan-a"));
        assertEquals(RobotBase.RobotId.ALPHABOT, RobotBase.robotIdFor("0000000000000000", "2026 new"));
        assertEquals(RobotBase.RobotId.UNKNOWN, RobotBase.robotIdFor("0000000000000000", "2026"));
    }
}
