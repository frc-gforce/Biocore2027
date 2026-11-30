package frc.robot.commands;

import frc.robot.subsystems.feed.Feed;
import frc.robot.subsystems.intakexshooter.IntakeXShooter;

/**
 * Collects balls through the shooter: spins the shooter wheel and runs the feed inwards.
 * Not bound to a button right now (the robot uses the back intake instead).
 */
public class IntakeCommand extends GenericCommand {
    private final IntakeXShooter intakeXShooter;
    private final Feed feed;

    /**
     * @param intakeXShooter The intake x shooter subsystem.
     * @param feed The feed subsystem.
     */
    public IntakeCommand(IntakeXShooter intakeXShooter, Feed feed) {
        this.intakeXShooter = intakeXShooter;
        this.feed = feed;
        addGenericRequirements(intakeXShooter, feed);
    }

    @Override
    public void initialize() {
        intakeXShooter.setMotorSpeed(3500); // RPM
        feed.intake();
    }

    @Override
    public void end(boolean interrupted) {
        intakeXShooter.setMotorSpeed(0);
        feed.stop();
    }
}
