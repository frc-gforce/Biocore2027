package frc.robot.commands;

import frc.robot.subsystems.backintake.BackIntake;
import org.littletonrobotics.junction.Logger;

/**
 * Raises (closes) the back intake while the command is active.
 * There is no position sensor, so the driver holds the button until the intake is closed.
 */
public class CloseIntakeCommand extends GenericCommand {
    private final BackIntake intake;

    public CloseIntakeCommand(BackIntake intake) {
        this.intake = intake;

        addGenericRequirements(intake);
    }

    @Override
    public void initialize() {
        // Logged so we can see in AdvantageScope when the intake arm is moving.
        Logger.recordOutput("BackIntake", true);
        intake.closeIntake();
    }

    @Override
    public void end(boolean interrupted) {
        Logger.recordOutput("BackIntake", false);
        intake.stopCloseIntake();
    }
}
