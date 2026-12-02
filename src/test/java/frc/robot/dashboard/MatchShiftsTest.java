package frc.robot.dashboard;

import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.dashboard.MatchShifts.Phase;
import frc.robot.dashboard.MatchShifts.State;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Checks the shift table from the 2026 game manual (table 6-3). */
class MatchShiftsTest {
    private static State teleop(double t, Alliance ours, Alliance firstInactive) {
        return MatchShifts.compute(false, true, t, ours, firstInactive);
    }

    @Test
    void transitionAndEndGameBothActive() {
        State s = teleop(135, Alliance.Red, Alliance.Red);
        assertEquals(Phase.TRANSITION, s.phase());
        assertTrue(s.ourActive());
        assertTrue(s.opponentActive());
        assertEquals(5, s.phaseTimeLeft(), 1e-9);

        s = teleop(10, Alliance.Red, Alliance.Red);
        assertEquals(Phase.END_GAME, s.phase());
        assertTrue(s.ourActive());
        assertEquals(-1, s.secondsToChange());
    }

    @Test
    void winnerOfAutoIsInactiveInShiftOne() {
        // Red scored more in auto -> red inactive in shifts 1 and 3, active in 2 and 4.
        assertFalse(teleop(120, Alliance.Red, Alliance.Red).ourActive());
        assertTrue(teleop(90, Alliance.Red, Alliance.Red).ourActive());
        assertFalse(teleop(70, Alliance.Red, Alliance.Red).ourActive());
        assertTrue(teleop(40, Alliance.Red, Alliance.Red).ourActive());

        // Blue (lost auto) is the opposite.
        assertTrue(teleop(120, Alliance.Blue, Alliance.Red).ourActive());
        assertFalse(teleop(90, Alliance.Blue, Alliance.Red).ourActive());
        assertFalse(teleop(120, Alliance.Blue, Alliance.Red).opponentActive());
    }

    @Test
    void timeToNextChange() {
        // Blue lost auto: active from 2:20 until shift 2 starts at 1:45.
        State s = teleop(135, Alliance.Blue, Alliance.Red);
        assertEquals(30, s.secondsToChange(), 1e-9);
        assertEquals(Phase.TRANSITION, s.phase());

        // Red won auto: inactive in shift 1, becomes active at 1:45.
        s = teleop(110, Alliance.Red, Alliance.Red);
        assertEquals(Phase.SHIFT_1, s.phase());
        assertEquals(5, s.secondsToChange(), 1e-9);
        assertFalse(s.canScore());
    }

    @Test
    void graceAndWarning() {
        // Red won auto: hub turns off at 2:10. One second later we can still score (fuel in flight).
        State s = teleop(129, Alliance.Red, Alliance.Red);
        assertFalse(s.ourActive());
        assertTrue(s.canScore());
        // 2 seconds before turning off -> warning.
        s = teleop(132, Alliance.Red, Alliance.Red);
        assertTrue(s.ourActive());
        assertTrue(s.warning());
    }

    @Test
    void unknownScheduleTreatedAsActive() {
        State s = teleop(120, Alliance.Red, null);
        assertFalse(s.scheduleKnown());
        assertTrue(s.ourActive());
    }

    @Test
    void timeline() {
        State s = teleop(100, Alliance.Red, Alliance.Red);
        assertArrayEquals(new boolean[]{true, true, false, true, false, true, true}, s.timeline());
        assertTrue(s.weWonAuto());
    }

    @Test
    void parsesGameData() {
        assertEquals(Alliance.Red, MatchShifts.parseGameData("R"));
        assertEquals(Alliance.Blue, MatchShifts.parseGameData("b"));
        assertNull(MatchShifts.parseGameData(""));
    }
}
