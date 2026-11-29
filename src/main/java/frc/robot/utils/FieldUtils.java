package frc.robot.utils;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;

/**
 * Field positions and alliance helpers. All positions are in meters, in the blue-origin field coordinates.
 */
public class FieldUtils {
    /** Center of the blue alliance hub. */
    public static final Translation2d blueHub = new Translation2d(4.62, 4.03);
    /** Center of the red alliance hub. */
    public static final Translation2d redHub = new Translation2d(11.92048, 4.03958);

    /** X position of the blue alliance zone line. Blue's zone is everything below this X. */
    public static final double blueAlliance = 3.977894;
    /** X position of the red alliance zone line. Red's zone is everything above this X. */
    public static final double redAlliance = 12.563096;

    /**
     * Angle added to the "robot to hub" direction when aiming.
     * The shooter is on the back of the robot, so the robot turns away from the hub
     * (about 180 degrees, tuned to 190).
     */
    public static final Rotation2d SHOOTER_AIM_OFFSET = Rotation2d.fromDegrees(190);

    /**
     * @return The position of our alliance's hub.
     */
    public static Translation2d getHubPose() {
        return isRedTeam() ? redHub : blueHub;
    }

    /**
     * @return {@code true} if we are on the red alliance, {@code false} if blue or unknown.
     */
    public static boolean isRedTeam() {
        var alliance = DriverStation.getAlliance();
        if (alliance.isPresent()) {
            return alliance.get() == DriverStation.Alliance.Red;
        }
        return false;
    }

    /**
     * @param pose The robot's pose.
     * @return {@code true} if the robot is inside our alliance zone.
     */
    public static boolean isInAllianceSide(Pose2d pose) {
        return isRedTeam() ? pose.getX() > redAlliance : pose.getX() < blueAlliance;
    }
}
