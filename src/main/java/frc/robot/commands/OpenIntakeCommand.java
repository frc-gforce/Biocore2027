package frc.robot.commands;

import frc.robot.subsystems.backintake.BackIntake;
import frc.robot.subsystems.feed.Feed;
import org.littletonrobotics.junction.Logger;

/**
 * Lowers (opens) the back intake while the command is active, and runs the feed slowly.
 * There is no position sensor, so the driver holds the button until the intake is open.
 * <p>
 * NOTE: this command uses the feed but does not require it, so another command can use the
 * feed at the same time.
 */
public class OpenIntakeCommand extends GenericCommand {
    private final BackIntake intake;
    private final Feed feed;

    public OpenIntakeCommand(BackIntake intake, Feed feed) {
        this.intake = intake;
        this.feed = feed;

        addGenericRequirements(intake);
    }

    @Override
    public void initialize() {
        // Logged so we can see in AdvantageScope when the intake arm is moving.
        Logger.recordOutput("BackIntake", true);
        intake.openIntake();
        feed.openIntake();
    }

    @Override
    public void end(boolean interrupted) {
        Logger.recordOutput("BackIntake", false);
        intake.stopOpenIntake();
        feed.stop();
    }
}
