// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * Robot-wide constants (numbers and booleans only, no logic).
 * <p>
 * Subsystem-specific settings that belong to one subsystem live in that subsystem's
 * {@code *Constants} record instead (see the {@code utils/*ConstantsFactory} classes).
 */
public final class Constants
{
    /** Driver controller settings. */
    public static class OperatorConstants
    {
        /** Driver Station USB port of the driver's controller. */
        public static final int DRIVER_CONTROLLER_PORT = 0;

        /**
         * How far the throttle must be pushed (0 to 1) to trigger shooting (push forward)
         * or intaking (pull back).
         */
        public static final double throttleThreshold = 0.8;

        /** Default target speed for {@link frc.robot.subsystems.intakexshooter.IntakeXShooter#ReadyToShoot()}. */
        public static final double SHOOTER_TARGET_SPEED = 10;
        /** Default allowed error around {@link #SHOOTER_TARGET_SPEED}. */
        public static final double SHOOTER_SPEED_ERROR = 1;
    }

    /** Shooter aiming and readiness settings shared by the shooting commands. */
    public static class ShooterConstants
    {
        /**
         * Angle (degrees) added to the robot-to-hub direction to get the heading the robot should face.
         * The shooter points out of the back of the robot (180°), plus a tuned correction.
         */
        public static final double HEADING_OFFSET_DEGREES = 190;

        /** The feed only pushes balls into the shooter when the flywheel is within this many RPM of the target. */
        public static final double READY_TOLERANCE_RPM = 40;
    }
}
