package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import frc.robot.utils.FieldUtils;

/**
 * Turns the robot in place until the shooter faces the hub, then finishes.
 */
public class AimAtHubCommand extends GenericCommand {

    /** PID on the robot heading (radians in, rad/s out). */
    private final PIDController controller;
    private final SwerveDriveSubsystem swerveDrive;

    public AimAtHubCommand(SwerveDriveSubsystem swerveDrive) {
        controller = new PIDController(4.0, 0.0, 0.2);
        // Angles wrap around, so -179° and 179° are treated as 2° apart instead of 358°.
        controller.enableContinuousInput(-Math.PI, Math.PI);
        // Counts as "aimed" when within 2 degrees.
        controller.setTolerance(Math.toRadians(2.0));
        this.swerveDrive = swerveDrive;
    }

    /** The heading the robot should face so the shooter points at the target. */
    private Rotation2d getTargetAngle(Translation2d targetPose, Translation2d robotPose) {
        Translation2d toHub = targetPose.minus(robotPose);
        return toHub.getAngle().plus(Rotation2d.fromDegrees(ShooterConstants.HEADING_OFFSET_DEGREES));
    }

    /** Rotation-only speeds that turn the robot towards the target. */
    private ChassisSpeeds getChassisSpeeds(Translation2d targetPose, Pose2d robotPose) {
        Rotation2d targetAngle = getTargetAngle(targetPose, robotPose.getTranslation());
        double omega = controller.calculate(robotPose.getRotation().getRadians(), targetAngle.getRadians());

        // Limit the turning speed to 3 rad/s.
        omega = MathUtil.clamp(omega, -3.0, 3.0);

        return new ChassisSpeeds(0, 0, omega);
    }

    private boolean isAimedAtHub() {
        return controller.atSetpoint();
    }

    @Override
    public void execute() {
        Translation2d targetPose = FieldUtils.getHubPose();
        Pose2d robotPose = swerveDrive.getPose();
        ChassisSpeeds chassisSpeeds = getChassisSpeeds(targetPose, robotPose);
        swerveDrive.driveRobotRelative(chassisSpeeds);
    }

    @Override
    public boolean isFinished() {
        return isAimedAtHub();
    }
}
