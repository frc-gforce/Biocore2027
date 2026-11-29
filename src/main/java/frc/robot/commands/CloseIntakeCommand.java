package frc.robot.commands;

import frc.robot.subsystems.backintake.BackIntake;
import org.littletonrobotics.junction.Logger;

/**
 * Raises (closes) the back intake while the command is active.
 */
public class CloseIntakeCommand extends GenericCommand {
    private final BackIntake intake;

    public CloseIntakeCommand(BackIntake intake) {
        this.intake = intake;
        addGenericRequirements(intake);
    }

    @Override
    public void initialize() {
        // Logs whether the intake arm motor is currently moving.
        Logger.recordOutput("BackIntake", true);
        intake.closeIntake();
    }

    @Override
    public void end(boolean interrupted) {
        Logger.recordOutput("BackIntake", false);
        intake.stopIntakeArm();
    }
}
