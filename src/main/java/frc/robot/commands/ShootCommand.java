package frc.robot.commands;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.feed.Feed;
import frc.robot.subsystems.intakexshooter.IntakeXShooter;
import frc.robot.subsystems.intakexshooter.SpeedLookupTable;
import org.littletonrobotics.junction.Logger;

import java.util.function.Supplier;

/**
 * Shoots from where the robot is standing (it does not aim or move the robot).
 * <p>
 * Every loop the shooter speed is picked from {@link SpeedLookupTable} using the distance to the hub.
 * Balls are only fed into the shooter once the flywheel is close enough to that speed.
 */
public class ShootCommand extends GenericCommand {
    private final IntakeXShooter intakeXShooter;
    private final Feed feed;

    private final Supplier<Translation2d> robotPose;
    private final Supplier<Translation2d> hubPose;

    private final SpeedLookupTable speedLookupTable;

    /**
     * @param intakeXShooter The intake x shooter subsystem.
     * @param feed The feed subsystem.
     * @param robotPose Gives the robot's current position on the field.
     * @param hubPose Gives the position of our alliance's hub.
     */
    public ShootCommand(IntakeXShooter intakeXShooter, Feed feed, Supplier<Translation2d> robotPose, Supplier<Translation2d> hubPose) {
        this.intakeXShooter = intakeXShooter;
        this.feed = feed;
        this.robotPose = robotPose;
        this.hubPose = hubPose;
        addGenericRequirements(intakeXShooter, feed);
        speedLookupTable = new SpeedLookupTable();
    }

    @Override
    public void initialize() {
        // Start spinning up right away. The feed waits until execute() sees the right speed.
        double speed = speedLookupTable.getSpeed(robotPose.get(), hubPose.get());
        Logger.recordOutput("IntakeXShooterSpeed", speed);
        intakeXShooter.setMotorSpeed(speed);
    }

    @Override
    public void execute() {
        double speed = speedLookupTable.getSpeed(robotPose.get(), hubPose.get());
        Logger.recordOutput("IntakeXShooterSpeed", speed);
        intakeXShooter.setMotorSpeed(speed);

        // Only feed balls when the flywheel is up to speed, otherwise they fall short.
        if (Math.abs(speed - intakeXShooter.getCurrentSpeed()) < ShooterConstants.READY_TOLERANCE_RPM) {
            Logger.recordOutput("Shooting", true);
            feed.shoot();
        }
        else {
            Logger.recordOutput("Shooting", false);
            feed.stop();
        }
    }

    @Override
    public void end(boolean interrupted) {
        intakeXShooter.setMotorSpeed(0);
        feed.stop();
        Logger.recordOutput("IntakeXShooterSpeed", 0.0);
    }
}
