package frc.robot.commands;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.subsystems.feed.Feed;
import frc.robot.subsystems.intakexshooter.IntakeXShooter;
import frc.robot.subsystems.intakexshooter.SpeedLookupTable;
import org.littletonrobotics.junction.Logger;

import java.util.function.Supplier;

/**
 * Command to control the shooter and feed subsystems to shoot fuels.
 * <br>
 * The shooter speed is picked from {@link SpeedLookupTable} by the distance from the robot to the hub,
 * and is updated every loop while the command runs.
 */
public class ShootCommand extends GenericCommand {
    private final IntakeXShooter intakeXShooter;
    private final Feed feed;

    private final Supplier<Translation2d> robotPose;
    private final Supplier<Translation2d> hubPose;

    private final SpeedLookupTable speedLookupTable;

    /**
     * Command to control the shooter and feed subsystems to shoot fuels.
     * @param intakeXShooter The intake x shooter subsystem.
     * @param feed The feed subsystem.
     * @param robotPose Supplies the robot's current position on the field.
     * @param hubPose Supplies the position of the hub we shoot at.
     */
    public ShootCommand(IntakeXShooter intakeXShooter, Feed feed, Supplier<Translation2d> robotPose, Supplier<Translation2d> hubPose) {
        this.intakeXShooter = intakeXShooter;
        this.feed = feed;
        this.robotPose = robotPose;
        this.hubPose = hubPose;
        this.speedLookupTable = new SpeedLookupTable();
        addGenericRequirements(intakeXShooter, feed);
    }

    @Override
    public void execute() {
        double speed = speedLookupTable.getSpeed(robotPose.get(), hubPose.get());
        Logger.recordOutput("IntakeXShooterSpeed", speed);
        intakeXShooter.setMotorSpeed(speed);

        // The feed starts right away and does not wait for the shooter to reach its speed.
        // (ShootOnTheMoveCommand waits until the speed is within 40 RPM.)
        Logger.recordOutput("Shooting", true);
        feed.shoot();
    }

    @Override
    public void end(boolean interrupted) {
        intakeXShooter.setMotorSpeed(0);
        feed.stop();
        Logger.recordOutput("IntakeXShooterSpeed", 0.0);
    }
}
