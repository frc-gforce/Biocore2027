package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import frc.robot.utils.FieldUtils;

/**
 * Turns the robot in place until the shooter faces our alliance's hub.
 * Ends when the robot is within 2 degrees of the target angle.
 */
public class AimAtHubCommand extends GenericCommand {
    /** Max turning speed in radians per second. */
    private static final double MAX_OMEGA = 3.0;

    /** PID controller for the robot's heading (input and output are in radians). */
    private final PIDController controller;
    private final SwerveDriveSubsystem swerveDrive;

    public AimAtHubCommand(SwerveDriveSubsystem swerveDrive) {
        controller = new PIDController(4.0, 0.0, 0.2);
        // -PI and PI are the same angle, so the robot always takes the short way around.
        controller.enableContinuousInput(-Math.PI, Math.PI);
        controller.setTolerance(Math.toRadians(2.0));
        this.swerveDrive = swerveDrive;
    }

    /**
     * @return The heading the robot needs so that the shooter points at the target.
     */
    private Rotation2d getTargetAngle(Translation2d targetPose, Translation2d robotPose) {
        Translation2d toHub = targetPose.minus(robotPose);
        return toHub.getAngle().plus(FieldUtils.SHOOTER_AIM_OFFSET);
    }

    /**
     * @return Speeds that only rotate the robot (no driving) towards the target angle.
     */
    private ChassisSpeeds getChassisSpeeds(Translation2d targetPose, Pose2d robotPose) {
        Rotation2d targetAngle = getTargetAngle(targetPose, robotPose.getTranslation());
        double omega = controller.calculate(robotPose.getRotation().getRadians(), targetAngle.getRadians());
        omega = MathUtil.clamp(omega, -MAX_OMEGA, MAX_OMEGA);

        return new ChassisSpeeds(0, 0, omega);
    }

    @Override
    public void execute() {
        Translation2d targetPose = FieldUtils.getHubPose();
        Pose2d robotPose = swerveDrive.getPose();
        swerveDrive.driveRobotRelative(getChassisSpeeds(targetPose, robotPose));
    }

    @Override
    public boolean isFinished() {
        return controller.atSetpoint();
    }
}
