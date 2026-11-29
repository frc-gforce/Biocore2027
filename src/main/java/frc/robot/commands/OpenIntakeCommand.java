package frc.robot.commands;

import frc.robot.subsystems.backintake.BackIntake;
import frc.robot.subsystems.feed.Feed;
import org.littletonrobotics.junction.Logger;

/**
 * Lowers (opens) the back intake while the command is active.
 * The feed motor also runs slowly at the same time.
 */
public class OpenIntakeCommand extends GenericCommand {
    private final BackIntake intake;
    private final Feed feed;

    public OpenIntakeCommand(BackIntake intake, Feed feed) {
        this.intake = intake;
        this.feed = feed;

        //TODO this command also uses the feed, but the feed is not a requirement.
        // Adding it would stop other feed commands (like shooting) while the intake opens.
        addGenericRequirements(intake);
    }

    @Override
    public void initialize() {
        // Logs whether the intake arm motor is currently moving.
        Logger.recordOutput("BackIntake", true);
        intake.openIntake();
        feed.openIntake();
    }

    @Override
    public void end(boolean interrupted) {
        Logger.recordOutput("BackIntake", false);
        intake.stopIntakeArm();
        feed.stop();
    }
}
