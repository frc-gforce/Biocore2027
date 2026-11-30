package frc.robot.subsystems.swervedrive;

import java.io.File;
import java.io.IOException;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants.ShooterConstants;
import frc.robot.utils.FieldUtils;
import frc.robot.utils.LimelightUtils;
import org.littletonrobotics.junction.Logger;
import swervelib.SwerveDrive;
import swervelib.math.SwerveMath;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.GenericSubsystem;

/**
 * The swerve drivetrain, built with YAGSL.
 * <p>
 * The modules, motor IDs, gyro and PID values are not in this file: YAGSL reads them from the
 * JSON files in {@code src/main/deploy/swerve}.
 * <p>
 * This subsystem also:
 * <ul>
 *   <li>Sets up PathPlanner's {@link AutoBuilder} so autos can drive the robot.</li>
 *   <li>Corrects the robot position (odometry) with the Limelight when it sees AprilTags.</li>
 * </ul>
 */
public class SwerveDriveSubsystem extends GenericSubsystem {

    /** Maximum robot speed in meters per second. */
    private final double maximumSpeed = 5.3;
    /** Folder with the YAGSL swerve configuration files. */
    private final File swerveJsonDirectory = new File(Filesystem.getDeployDirectory(), "swerve");
    private SwerveDrive swerveDrive;

    /** Where the robot thinks it is when the code starts (until the Limelight corrects it). */
    private final Pose2d startPose = new Pose2d(3.5, 0.5, new Rotation2d(0));

    //TODO add constants
    public SwerveDriveSubsystem() {
        super("SwerveDriveSubsystem");
        try {
            swerveDrive = new SwerveParser(swerveJsonDirectory).createSwerveDrive(maximumSpeed);
        } catch (IOException e) {
            e.printStackTrace();
        }
        // Publish a lot of swerve data to NetworkTables (useful for debugging, uses more bandwidth).
        SwerveDriveTelemetry.verbosity = SwerveDriveTelemetry.TelemetryVerbosity.HIGH;

        // Let PathPlanner drive the robot. The robot settings (mass, wheel size...) come from the PathPlanner GUI.
        RobotConfig config;
        try {
            final boolean enableFeedforward = true;
            config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                    swerveDrive::getPose,          // where the robot is
                    swerveDrive::resetOdometry,    // reset the position at the start of an auto
                    swerveDrive::getRobotVelocity, // current robot-relative speed
                    (speeds, feedForward) -> {     // how to drive
                        if (enableFeedforward) {
                            swerveDrive.drive(
                                    speeds,
                                    swerveDrive.kinematics.toSwerveModuleStates(speeds),
                                    feedForward.linearForces()
                            );
                        }
                        else {
                            swerveDrive.setChassisSpeeds(speeds);
                        }
                    },
                    new PPHolonomicDriveController(
                            new PIDConstants(5.0, 0.0, 0.0), // translation PID
                            new PIDConstants(5.0, 0.0, 0.0)  // rotation PID
                    ),
                    config,
                    FieldUtils::isRedTeam,         // flip paths to the red side when we are red
                    this
            );
        } catch (Exception e) {
            e.printStackTrace();
        }
        swerveDrive.resetOdometry(startPose);
    }

    /** @return The robot's position on the field (blue-origin coordinates). */
    public Pose2d getPose() {
        return swerveDrive.getPose();
    }

    /** @return A command that keeps the robot stopped. It never ends by itself. */
    public Command stop() {
        return driveCommand(() -> 0, () -> 0, () -> 0, () -> 0);
    }

    /** Drives relative to the robot (forward = the robot's front). */
    public void driveRobotRelative(ChassisSpeeds velocity) {
        swerveDrive.drive(velocity);
    }

    /** @return A command that keeps driving relative to the robot with the given speeds. */
    public Command driveRobotRelative(Supplier<ChassisSpeeds> velocity) {
        return run(() -> swerveDrive.drive(velocity.get()));
    }

    /** @return A command that drives forward at 1 m/s (for testing). */
    public Command driveForward() {
        return run(() -> {
            swerveDrive.drive(new Translation2d(1, 0), 0, false, false);
        });
    }

    /**
     * Command to drive the robot using translative values and heading as a setpoint.
     *
     * @param translationX Translation in the X direction.
     * @param translationY Translation in the Y direction.
     * @param headingX     Heading X to calculate angle of the joystick.
     * @param headingY     Heading Y to calculate angle of the joystick.
     * @return Drive command.
     */
    public Command driveCommand(DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier headingX,
                                DoubleSupplier headingY) {
        return run(() -> {

            Translation2d scaledInputs = SwerveMath.scaleTranslation(new Translation2d(translationX.getAsDouble(),
                    translationY.getAsDouble()), 0.8);

            // Make the robot move
            driveFieldOriented(swerveDrive.swerveController.getTargetSpeeds(scaledInputs.getX(), scaledInputs.getY(),
                    headingX.getAsDouble(),
                    headingY.getAsDouble(),
                    swerveDrive.getOdometryHeading().getRadians(),
                    swerveDrive.getMaximumChassisVelocity()));
            Logger.recordOutput("JoystickA", new Translation2d(translationX.getAsDouble(), translationY.getAsDouble()));
            Logger.recordOutput("JoystickB", new Translation2d(headingX.getAsDouble(), headingY.getAsDouble()));
        });
    }

    /**
     * Command to drive the robot using translative values and heading as angular velocity.
     *
     * @param translationX     Translation in the X direction.
     * @param translationY     Translation in the Y direction.
     * @param angularRotationX Rotation of the robot to set
     * @return Drive command.
     */
    public Command driveCommand(DoubleSupplier translationX, DoubleSupplier translationY, DoubleSupplier angularRotationX) {
        return asSubsystemCommand(run(() -> {
                    // Make the robot move
                    swerveDrive.drive(new Translation2d(translationX.getAsDouble() * swerveDrive.getMaximumChassisVelocity(),
                                    translationY.getAsDouble() * swerveDrive.getMaximumChassisVelocity()),
                            angularRotationX.getAsDouble() * swerveDrive.getMaximumChassisAngularVelocity(),
                            false,
                            false);
                }),
                "DriveCommand");
    }

    /** Drives relative to the field (uses the field's X/Y axes, not the direction the robot faces). */
    public void driveFieldOriented(ChassisSpeeds velocity) {
        swerveDrive.driveFieldOriented(velocity);
    }

    /** @return A command that keeps driving relative to the field with the given speeds. */
    public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
        return run(() -> swerveDrive.driveFieldOriented(velocity.get()));
    }

    /** Tells the robot it is now at {@code pose}. */
    public void resetOdometry(Pose2d pose) {
        swerveDrive.resetOdometry(pose);
    }

    @Override
    protected void subsystemPeriodic() {
        log();
        // If the Limelight sees AprilTags, use its position to correct the odometry.
        if (LimelightUtils.getTagCount() > 0) {
            swerveDrive.addVisionMeasurement(LimelightUtils.getPose2d(), Timer.getFPGATimestamp());
        }
    }

    /** @return The YAGSL swerve drive object, for features this class does not wrap. */
    public SwerveDrive getSwerveDrive() {
        return swerveDrive;
    }

    private void log() {
        Translation2d hubPose = FieldUtils.getHubPose();
        Logger.recordOutput(getLogPath() + "/Pose", swerveDrive.getPose());
        Logger.recordOutput(getLogPath() + "/Pose/HubDistance", getPose().getTranslation().getDistance(hubPose));
        Logger.recordOutput(getLogPath() + "/Pose/HubAimed", Math.abs(hubPose.minus(getPose().getTranslation()).getAngle().plus(Rotation2d.fromDegrees(ShooterConstants.HEADING_OFFSET_DEGREES)).getRadians()) - Math.abs(getPose().getRotation().getRadians()) >= Math.toRadians(2) );
        Logger.recordOutput(getLogPath() + "/Vision", LimelightUtils.getPose2d());
        Logger.recordOutput(getLogPath() + "/Vision/TagCount", LimelightUtils.getTagCount());
    }
}
