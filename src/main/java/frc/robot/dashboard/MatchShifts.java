package frc.robot.dashboard;

import edu.wpi.first.wpilibj.DriverStation.Alliance;

/**
 * REBUILT (2026) hub shift logic, straight from the game manual (section 6.4, tables 6-2 and 6-3).
 * <p>
 * TELEOP is 2:20 long and split into:
 * <pre>
 *   TRANSITION  2:20 - 2:10   both hubs active
 *   SHIFT 1     2:10 - 1:45   alliance that won AUTO is INACTIVE
 *   SHIFT 2     1:45 - 1:20   alternates
 *   SHIFT 3     1:20 - 0:55   alternates
 *   SHIFT 4     0:55 - 0:30   alternates
 *   END GAME    0:30 - 0:00   both hubs active
 * </pre>
 * The FMS game data ("R" or "B") says which alliance's hub is inactive in SHIFT 1.
 * <p>
 * This class is pure math (no WPILib calls) so it can be unit tested.
 */
public final class MatchShifts {
    /** Fuel is still counted for 3 s after a hub turns off. Minus ~1 s flight time = 2 s to keep shooting. */
    public static final double SCORE_GRACE_SECONDS = 2.0;
    /** Fuel shot this long before our hub turns on lands after it is on (flight time), so it still counts. */
    public static final double SHOOT_LEAD_SECONDS = 0.3;
    /** The field lights start pulsing 3 s before a hub turns off. */
    public static final double WARNING_SECONDS = 3.0;

    public static final double AUTO_LENGTH = 20.0;
    public static final double TELEOP_LENGTH = 140.0;

    /** Timeline segments, in order. Index matches {@link State#timeline()}. */
    public enum Phase {
        AUTO("AUTO"),
        TRANSITION("TRANSITION"),
        SHIFT_1("SHIFT 1"),
        SHIFT_2("SHIFT 2"),
        SHIFT_3("SHIFT 3"),
        SHIFT_4("SHIFT 4"),
        END_GAME("END GAME"),
        DISABLED("DISABLED");

        public final String label;

        Phase(String label) {
            this.label = label;
        }
    }

    /** Teleop timer value (seconds left) at which each teleop segment STARTS: transition, shift 1..4, end game. */
    private static final double[] TELEOP_STARTS = {140, 130, 105, 80, 55, 30};

    /**
     * Everything the dashboard needs to know about hub shifts right now.
     *
     * @param phase              current match segment
     * @param phaseTimeLeft      seconds left in this segment
     * @param ourActive          our hub counts fuel right now
     * @param opponentActive     opponent hub counts fuel right now
     * @param scheduleKnown      false in teleop shifts when there is no game data yet
     * @param secondsToChange    seconds until OUR hub flips (active <-> inactive), -1 if it won't flip again
     * @param canScore           shooting now will (most likely) count: active, last-shots grace, or lead-in
     * @param warning            our hub turns off within {@link #WARNING_SECONDS}
     * @param timeline           our hub status for [auto, transition, shift1..4, end game]
     * @param weWonAuto          true when our hub is the one inactive in SHIFT 1
     */
    public record State(
            Phase phase,
            double phaseTimeLeft,
            boolean ourActive,
            boolean opponentActive,
            boolean scheduleKnown,
            double secondsToChange,
            boolean canScore,
            boolean warning,
            boolean[] timeline,
            boolean weWonAuto
    ) {}

    private MatchShifts() {}

    /**
     * @param auto          robot is in autonomous
     * @param teleop        robot is in teleop
     * @param matchTime     seconds left in the current period (auto: 20 to 0, teleop: 140 to 0)
     * @param ours          our alliance (null if unknown)
     * @param firstInactive alliance whose hub is inactive in SHIFT 1 (null if unknown)
     */
    public static State compute(boolean auto, boolean teleop, double matchTime, Alliance ours, Alliance firstInactive) {
        boolean known = ours != null && firstInactive != null;
        boolean weInactiveFirst = known && ours == firstInactive;
        boolean[] timeline = new boolean[7];
        for (int i = 0; i < 7; i++) {
            timeline[i] = ourActiveIn(i, known, weInactiveFirst);
        }

        if (auto) {
            double t = clamp(matchTime, 0, AUTO_LENGTH);
            return new State(Phase.AUTO, t, true, true, known, -1, true, false, timeline, weInactiveFirst);
        }
        if (!teleop) {
            return new State(Phase.DISABLED, 0, false, false, known, -1, false, false, timeline, weInactiveFirst);
        }

        double t = clamp(matchTime, 0, TELEOP_LENGTH);
        int seg = 0; // 0 = transition ... 5 = end game
        while (seg < 5 && t <= TELEOP_STARTS[seg + 1]) {
            seg++;
        }
        int idx = seg + 1; // index into timeline / Phase
        double segEnd = seg < 5 ? TELEOP_STARTS[seg + 1] : 0;
        double phaseLeft = t - segEnd;
        double elapsed = TELEOP_STARTS[seg] - t;

        boolean ourActive = timeline[idx];
        boolean oppActive = (idx == 1 || idx == 6) || !known || !ourActive;

        // Seconds until our hub flips.
        double toChange = -1;
        for (int j = idx + 1; j < 7; j++) {
            if (timeline[j] != ourActive) {
                toChange = t - TELEOP_STARTS[j - 1];
                break;
            }
        }

        boolean prevActive = timeline[idx - 1];
        boolean grace = !ourActive && prevActive && elapsed < SCORE_GRACE_SECONDS;
        boolean leadIn = !ourActive && toChange >= 0 && toChange <= SHOOT_LEAD_SECONDS;
        boolean canScore = ourActive || grace || leadIn;
        boolean warning = ourActive && toChange >= 0 && toChange <= WARNING_SECONDS;

        return new State(Phase.values()[idx], phaseLeft, ourActive, oppActive, known || idx == 1 || idx == 6,
                toChange, canScore, warning, timeline, weInactiveFirst);
    }

    /** Our hub status in timeline segment i. Unknown schedule counts as active (we can't know better). */
    private static boolean ourActiveIn(int i, boolean known, boolean weInactiveFirst) {
        if (i <= 1 || i == 6 || !known) {
            return true;
        }
        boolean oddShift = (i - 1) % 2 == 1; // shift 1 and 3
        return oddShift != weInactiveFirst;
    }

    /** Parses FMS game data: "R" or "B" = alliance whose hub is inactive first. */
    public static Alliance parseGameData(String gameData) {
        if (gameData == null || gameData.isEmpty()) {
            return null;
        }
        return switch (Character.toUpperCase(gameData.charAt(0))) {
            case 'R' -> Alliance.Red;
            case 'B' -> Alliance.Blue;
            default -> null;
        };
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
