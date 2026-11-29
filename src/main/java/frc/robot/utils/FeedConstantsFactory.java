package frc.robot.utils;

import frc.robot.subsystems.feed.FeedConstants;

public class FeedConstantsFactory {
    /**
     * Create the default constants for the feed subsystem
     * @return The default constants
     */
    public static FeedConstants createConstants() {
        return new FeedConstants("Robot/Feed");
    }
}
