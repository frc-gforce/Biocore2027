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
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.GenericSubsystem;
import frc.robot.utils.FieldUtils;
import frc.robot.utils.LimelightUtils;
import org.littletonrobotics.junction.Logger;
import swervelib.SwerveDrive;
import swervelib.math.SwerveMath;
import swervelib.parser.SwerveParser;
import swervelib.telemetry.SwerveDriveTelemetry;

/**
 * The swerve drivetrain, built with YAGSL.
 * <br>
 * The modules, motors and gyro are configured in the JSON files in {@code src/main/deploy/swerve}.
 * This subsystem also sets up PathPlanner and adds Limelight vision to the odometry.
 */
public class SwerveDriveSubsystem extends GenericSubsystem {
    /** Max drive speed in meters per second. */
    private static final double MAXIMUM_SPEED = 5.3;

    /** Where the robot thinks it is when the code starts. */
    private static final Pose2d START_POSE = new Pose2d(3.5, 0.5, new Rotation2d(0));

    private final File swerveJsonDirectory = new File(Filesystem.getDeployDirectory(), "swerve");
    private SwerveDrive swerveDrive;

    //TODO add constants
    public SwerveDriveSubsystem() {
        super("SwerveDriveSubsystem");
        try {
            swerveDrive = new SwerveParser(swerveJsonDirectory).createSwerveDrive(MAXIMUM_SPEED);
        } catch (IOException e) {
            e.printStackTrace();
        }
        SwerveDriveTelemetry.verbosity = SwerveDriveTelemetry.TelemetryVerbosity.HIGH;

        configurePathPlanner();
        swerveDrive.resetOdometry(START_POSE);
    }

    /**
     * Lets PathPlanner read the robot's pose and drive it when following paths.
     * The robot settings (mass, size, ...) come from the PathPlanner GUI.
     */
    private void configurePathPlanner() {
        try {
            RobotConfig config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                    swerveDrive::getPose,
                    swerveDrive::resetOdometry,
                    swerveDrive::getRobotVelocity,
                    // Drive with PathPlanner's feedforwards for more accurate path following.
                    (speeds, feedForward) -> swerveDrive.drive(
                            speeds,
                            swerveDrive.kinematics.toSwerveModuleStates(speeds),
                            feedForward.linearForces()
                    ),
                    new PPHolonomicDriveController(
                            new PIDConstants(5.0, 0.0, 0.0), // translation PID
                            new PIDConstants(5.0, 0.0, 0.0)  // rotation PID
                    ),
                    config,
                    // Flip the paths to the red side of the field when we are on the red alliance.
                    FieldUtils::isRedTeam,
                    this
            );
        } catch (Exception e) {
            e.printStackTrace();
        }
    }

    /**
     * @return The robot's current pose on the field (odometry + vision).
     */
    public Pose2d getPose() {
        return swerveDrive.getPose();
    }

    /**
     * @return A command that keeps the robot still.
     */
    public Command stop() {
        return driveCommand(() -> 0, () -> 0, () -> 0, () -> 0);
    }

    /**
     * Drives the robot relative to itself (forward is the front of the robot).
     */
    public void driveRobotRelative(ChassisSpeeds velocity) {
        swerveDrive.drive(velocity);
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
     * Drives the robot relative to the field (forward is away from the driver station).
     */
    public void driveFieldOriented(ChassisSpeeds velocity) {
        swerveDrive.driveFieldOriented(velocity);
    }

    /**
     * @return A command that keeps driving field oriented with the given speeds.
     */
    public Command driveFieldOriented(Supplier<ChassisSpeeds> velocity) {
        return run(() -> swerveDrive.driveFieldOriented(velocity.get()));
    }

    /**
     * Tells the robot where it is on the field.
     */
    public void resetOdometry(Pose2d pose) {
        swerveDrive.resetOdometry(pose);
    }

    @Override
    protected void subsystemPeriodic() {
        log();
        // Correct the odometry with the Limelight when it sees at least one AprilTag.
        if (LimelightUtils.getTagCount() > 0) {
            swerveDrive.addVisionMeasurement(LimelightUtils.getPose2d(), Timer.getFPGATimestamp());
        }
    }

    /**
     * @return The YAGSL swerve drive object.
     */
    public SwerveDrive getSwerveDrive() {
        return swerveDrive;
    }

    private void log() {
        Translation2d hubPose = FieldUtils.getHubPose();
        Logger.recordOutput(getLogPath() + "/Pose", swerveDrive.getPose());
        Logger.recordOutput(getLogPath() + "/Pose/HubDistance", getPose().getTranslation().getDistance(hubPose));
        Logger.recordOutput(getLogPath() + "/Pose/HubAimed", Math.abs(hubPose.minus(getPose().getTranslation()).getAngle().plus(FieldUtils.SHOOTER_AIM_OFFSET).getRadians()) - Math.abs(getPose().getRotation().getRadians()) >= Math.toRadians(2) );
        Logger.recordOutput(getLogPath() + "/Vision", LimelightUtils.getPose2d());
        Logger.recordOutput(getLogPath() + "/Vision/TagCount", LimelightUtils.getTagCount());
    }
}
