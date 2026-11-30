package frc.robot.commands;


import frc.robot.controller.GenericCommandController;
import frc.robot.subsystems.tankdrive.TankDrive;

import static edu.wpi.first.math.MathUtil.applyDeadband;


/**
 * Tank drive for the {@link TankDrive}: left stick Y = left side, right stick Y = right side.
 * Kept for the tank drive robot; the current robot uses swerve.
 */
public class DriveTankCommand extends GenericCommand {
    private final TankDrive tankDrive;
    private final GenericCommandController driver;

    public DriveTankCommand(TankDrive tankDrive, GenericCommandController driver) {
        this.tankDrive = tankDrive;
        this.driver = driver;
        addRequirements(this.tankDrive);
    }

    @Override
    public void execute() {
        double left = -driver.getLeftY();
        double right = -driver.getRightY();

        left = applyDeadband(left, 0.1);
        right = applyDeadband(right, 0.1);

        // Square the inputs (keeping the sign) for finer control at low speeds.
        left = Math.copySign(Math.pow(left, 2), left);
        right = Math.copySign(Math.pow(right, 2), right);

        tankDrive.tankDrive(left, right);
    }

    @Override
    public boolean isFinished() {
        // Runs until it is interrupted (it is meant to be a default command).
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        tankDrive.tankDrive(0, 0);
    }
}
