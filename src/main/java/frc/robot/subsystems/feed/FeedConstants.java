package frc.robot.subsystems.feed;

/**
 * Constants for the feed subsystem
 * @param logPath The path to the log
 * @param speedLogPath The path to the log for speed data
 */
public record FeedConstants(
        String logPath,
        String speedLogPath
) {
    /**
     * Constants for the feed subsystem, with the speed log under {@code logPath + "/Speed"}.
     * @param logPath The path to the log
     */
    public FeedConstants(String logPath) {
        this(
                logPath,
                logPath + "/Speed"
        );
    }
}
