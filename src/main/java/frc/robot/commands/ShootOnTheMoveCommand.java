package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.feed.Feed;
import frc.robot.subsystems.intakexshooter.IntakeXShooter;
import frc.robot.subsystems.intakexshooter.SpeedLookupTable;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import frc.robot.utils.FieldUtils;
import org.littletonrobotics.junction.Logger;
import swervelib.SwerveInputStream;

import static edu.wpi.first.units.Units.*;

/**
 * Lets the driver keep driving (at reduced speed) while YAGSL turns the robot to face the hub.
 * The shooter speed is picked from the distance to the hub, and balls are fed only when the
 * robot is aimed and the flywheel is up to speed.
 */
public class ShootOnTheMoveCommand extends GenericCommand {
    private final SwerveDriveSubsystem swerveDrive;
    private final IntakeXShooter intakeXShooter;
    private final Feed feed;

    /** The driver's joystick input, with auto-aim at the hub added on top. */
    private final SwerveInputStream shootOnTHeMoveInputSteam;
    /** True when the robot has been pointing at the hub for a short moment. */
    private final Trigger aimedAtHub;

    private final SpeedLookupTable speedLookupTable;

    /**
     * @param driveInputStream The normal driving input. It is copied, so the original is not changed.
     */
    public ShootOnTheMoveCommand(SwerveDriveSubsystem swerveDrive, IntakeXShooter intakeXShooter, Feed feed, SwerveInputStream driveInputStream) {
        this.swerveDrive = swerveDrive;
        this.intakeXShooter = intakeXShooter;
        this.feed = feed;
        this.shootOnTHeMoveInputSteam = driveInputStream.copy()
                // Turn the robot to face the hub.
                .aim(() -> new Pose2d(
                        FieldUtils.getHubPose(),
                        Rotation2d.kZero
                ))
                .aimWhile(true)
                // The shooter is on the back of the robot, so aim the back (plus a tuned correction).
                .aimHeadingOffset(Rotation2d.fromDegrees(ShooterConstants.HEADING_OFFSET_DEGREES))
                .aimHeadingOffset(true)
                // Drive at 30% speed while shooting so the robot stays stable.
                .scaleTranslation(0.3)
                // Aim at where the robot will be 0.12 s from now, to make up for the delay.
                .aimLookahead(Seconds.of(0.12));
        // Aimed = within 2 degrees, and stayed there for 0.05 s.
        this.aimedAtHub = shootOnTHeMoveInputSteam
                .aimLock(Degrees.of(2))
                .debounce(0.05);
        this.speedLookupTable = new SpeedLookupTable();

        addGenericRequirements(this.feed, this.intakeXShooter, this.swerveDrive);
    }

    @Override
    public void execute() {
        Pose2d pose = swerveDrive.getPose();
        Translation2d hubPose = FieldUtils.getHubPose();

        // Drive using the joystick, while YAGSL controls the rotation to aim at the hub.
        ChassisSpeeds chassisSpeeds = shootOnTHeMoveInputSteam.aim(new Pose2d(hubPose, Rotation2d.kZero)).aimWhile(true).get();
        swerveDrive.driveFieldOriented(chassisSpeeds);

        double speed = speedLookupTable.getSpeed(pose, hubPose);
        Logger.recordOutput("IntakeXShooterSpeed", speed);
        intakeXShooter.setMotorSpeed(speed);

        // Feed only when the flywheel is up to speed AND the robot is aimed at the hub.
        if (Math.abs(speed - intakeXShooter.getCurrentSpeed()) < ShooterConstants.READY_TOLERANCE_RPM && isAimedAtHub()) {
            Logger.recordOutput("Shooting", true);
            feed.shoot();
        } else {
            Logger.recordOutput("Shooting", false);
            feed.stop();
        }
    }

    private boolean isAimedAtHub() {
        return aimedAtHub.getAsBoolean();
    }

    @Override
    public void end(boolean interrupted) {
        intakeXShooter.setMotorSpeed(0);
        feed.stop();
    }
}
