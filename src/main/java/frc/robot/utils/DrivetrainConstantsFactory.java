package frc.robot.utils;

import frc.robot.subsystems.tankdrive.TankDriveConstants;

/** Creates the constants for the tank drive subsystem. */
public class DrivetrainConstantsFactory {
    /**
     * Create the default constants for the drivetrain subsystem
     * @return The default constants
     */
    public static TankDriveConstants createDrivetrainConstants() {
        return new TankDriveConstants("Robot/Drivetrain", 0.6); // track width: 0.6 m
    }
}
