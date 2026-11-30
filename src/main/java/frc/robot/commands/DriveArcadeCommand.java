package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.controller.GenericCommandController;
import frc.robot.subsystems.tankdrive.TankDrive;
import org.littletonrobotics.junction.Logger;

import static edu.wpi.first.math.MathUtil.applyDeadband;


/**
 * Arcade drive for the {@link TankDrive}: left stick Y = forward/backward, right stick X = turn.
 * Kept for the tank drive robot; the current robot uses swerve.
 */
public class DriveArcadeCommand extends GenericCommand {
    private final TankDrive tankDrive;
    private final GenericCommandController driver;


    public DriveArcadeCommand(TankDrive tankDrive, GenericCommandController driver) {
        this.tankDrive = tankDrive;
        this.driver = driver;

        addRequirements(this.tankDrive);
    }

    @Override
    public void execute() {
        double forward = -driver.getLeftY();
        double right = -driver.getRightX();

        // Max power from the "Drive Power %" dashboard value (0-100), as a 0-1 multiplier.
        double pct = SmartDashboard.getNumber("Drive Power %", 100.0);
        pct = Math.max(0.0, Math.min(100.0, pct));
        double power = pct / 100.0;

        forward = applyDeadband(forward, 0.1);
        right = applyDeadband(right, 0.1);

        // Square the inputs (keeping the sign) for finer control at low speeds.
        forward = Math.copySign(Math.pow(forward, 2), forward);
        right = Math.copySign(Math.pow(right, 2), right);

        forward = forward * power;
        right = right * power;

        Logger.recordOutput("ActiveCommands/DriveArcadeForwordCommand", forward);
        Logger.recordOutput("ActiveCommands/DriveArcadeRightCommand", right);

        // TODO this drives at a fixed test speed and ignores the joystick values above.
        //  For normal arcade driving use: tankDrive.arcadeDrive(forward, right);
        tankDrive.driveRobotRelative(new ChassisSpeeds(1, 0, Math.PI));
    }

    @Override
    public boolean isFinished() {
        // Runs until it is interrupted (it is meant to be a default command).
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        tankDrive.arcadeDrive(0, 0);
    }
}
