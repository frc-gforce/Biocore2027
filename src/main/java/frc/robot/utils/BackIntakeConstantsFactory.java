package frc.robot.utils;

import frc.robot.subsystems.backintake.BackIntakeConstants;

/** Creates the constants for the back intake subsystem. */
public class BackIntakeConstantsFactory {
    /**
     * Create the default constants for the back intake subsystem
     * @return The default constants
     */
    public static BackIntakeConstants createConstants() {
        return new BackIntakeConstants("Robot/BackIntake");
    }
}
