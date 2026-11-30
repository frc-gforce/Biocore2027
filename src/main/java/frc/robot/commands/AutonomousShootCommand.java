package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.feed.Feed;
import frc.robot.subsystems.intakexshooter.IntakeXShooter;

/**
 * Runs the shooter and feed for a fixed amount of time. Not used right now.
 * <p>
 * NOTE: {@link IntakeXShooter#setMotorSpeed(double)} now takes RPM, so the speed of {@code 1}
 * below is 1 RPM (almost stopped). Change it to a real RPM before using this command.
 */
public class AutonomousShootCommand extends GenericCommand{
    private final IntakeXShooter intakeXShooter;
    private final Feed feed;
    /** How long to shoot for, in seconds. */
    private final double commandRunTime;

    /** FPGA time (seconds) when the command started. */
    private double commandStart;

    public AutonomousShootCommand(IntakeXShooter intakeXShooter, Feed feed, double commandRunTime) {
        this.intakeXShooter = intakeXShooter;
        this.feed = feed;
        this.commandRunTime = commandRunTime;
        addGenericRequirements(intakeXShooter, feed);
    }

    @Override
    public void initialize() {
        commandStart = Timer.getFPGATimestamp();
        intakeXShooter.setMotorSpeed(1);
        feed.shoot();
    }

    @Override
    public boolean isFinished() {
        return Timer.getFPGATimestamp() > commandStart + commandRunTime;
    }

    @Override
    public void end(boolean interrupted) {
        intakeXShooter.setMotorSpeed(0);
        feed.stop();
    }
}
