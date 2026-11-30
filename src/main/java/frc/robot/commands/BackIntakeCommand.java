package frc.robot.commands;

import frc.robot.subsystems.backintake.BackIntake;

/**
 * Runs the back intake rollers while the command is active, and stops them when it ends.
 */
public class BackIntakeCommand extends GenericCommand {
    private final BackIntake intake;

    public BackIntakeCommand(BackIntake intake) {
        this.intake = intake;

        addGenericRequirements(intake);
    }

    @Override
    public void initialize() {
        intake.intake();
    }

    @Override
    public void end(boolean interrupted) {
        intake.stopIntake();
    }
}
