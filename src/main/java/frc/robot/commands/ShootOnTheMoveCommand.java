package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.feed.Feed;
import frc.robot.subsystems.intakexshooter.IntakeXShooter;
import frc.robot.subsystems.intakexshooter.SpeedLookupTable;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import frc.robot.utils.FieldUtils;
import org.littletonrobotics.junction.Logger;
import swervelib.SwerveInputStream;

import static edu.wpi.first.units.Units.*;

/**
 * Lets the driver keep driving (at 30% speed) while the robot automatically turns to face the hub and shoots.
 * Balls are fed only when the shooter is at speed and the robot is aimed at the hub.
 */
public class ShootOnTheMoveCommand extends GenericCommand {
    /** How close (in RPM) the shooter must be to the target speed before we feed balls. */
    private static final double SPEED_TOLERANCE_RPM = 40;

    private final SwerveDriveSubsystem swerveDrive;
    private final IntakeXShooter intakeXShooter;
    private final Feed feed;

    /** The driver's joystick input, with the rotation replaced by automatic aiming at the hub. */
    private final SwerveInputStream aimInputStream;
    /** True when the robot has been pointed at the hub (within 2 degrees) for at least 0.05 seconds. */
    private final Trigger aimedAtHub;

    private final SpeedLookupTable speedLookupTable;

    /**
     * @param swerveDrive      The swerve drive subsystem.
     * @param intakeXShooter   The intake x shooter subsystem.
     * @param feed             The feed subsystem.
     * @param driveInputStream The driver's normal joystick input. A copy is made, the original is not changed.
     */
    public ShootOnTheMoveCommand(SwerveDriveSubsystem swerveDrive, IntakeXShooter intakeXShooter, Feed feed, SwerveInputStream driveInputStream) {
        this.swerveDrive = swerveDrive;
        this.intakeXShooter = intakeXShooter;
        this.feed = feed;
        this.aimInputStream = driveInputStream.copy()
                .aim(() -> new Pose2d(
                        FieldUtils.getHubPose(),
                        Rotation2d.kZero
                ))
                .aimWhile(true)
                .aimHeadingOffset(FieldUtils.SHOOTER_AIM_OFFSET)
                .aimHeadingOffset(true)
                .scaleTranslation(0.3)
                // Aim where the robot will be in 0.12 s, to make up for the robot moving.
                .aimLookahead(Seconds.of(0.12));
        this.aimedAtHub = aimInputStream
                .aimLock(Degrees.of(2))
                .debounce(0.05);
        this.speedLookupTable = new SpeedLookupTable();

        addGenericRequirements(this.feed, this.intakeXShooter, this.swerveDrive);
    }

    @Override
    public void execute() {
        Pose2d pose = swerveDrive.getPose();
        Translation2d hubPose = FieldUtils.getHubPose();

        // Drive with the driver's input while turning towards the hub.
        ChassisSpeeds chassisSpeeds = aimInputStream.aim(new Pose2d(hubPose, Rotation2d.kZero)).aimWhile(true).get();
        swerveDrive.driveFieldOriented(chassisSpeeds);

        double speed = speedLookupTable.getSpeed(pose, hubPose);
        Logger.recordOutput("IntakeXShooterSpeed", speed);
        intakeXShooter.setMotorSpeed(speed);

        boolean shooterAtSpeed = Math.abs(speed - intakeXShooter.getCurrentSpeed()) < SPEED_TOLERANCE_RPM;
        if (shooterAtSpeed && aimedAtHub.getAsBoolean()) {
            Logger.recordOutput("Shooting", true);
            feed.shoot();
        } else {
            Logger.recordOutput("Shooting", false);
            feed.stop();
        }
    }

    @Override
    public void end(boolean interrupted) {
        intakeXShooter.setMotorSpeed(0);
        feed.stop();
    }
}
