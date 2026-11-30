package frc.robot.utils;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;

/**
 * Field positions and alliance helpers.
 * <p>
 * All positions are in meters, in WPILib's blue-origin field coordinates
 * (0,0 is the corner on the blue alliance wall).
 */
public class FieldUtils {
    /** Center of the blue hub. */
    public static final Translation2d blueHub = new Translation2d(4.62, 4.03);
    /** Center of the red hub. */
    public static final Translation2d redHub = new Translation2d(11.92048, 4.03958);

    /** X of the line that ends the blue alliance zone. The blue zone is everything with a smaller X. */
    public static final double blueAlliance = 3.977894;
    /** X of the line that ends the red alliance zone. The red zone is everything with a bigger X. */
    public static final double redAlliance = 12.563096;

    /** @return The position of our alliance's hub. */
    public static Translation2d getHubPose() {
        return isRedTeam() ? redHub : blueHub;
    }

    /** @return {@code true} if we are on the red alliance. Defaults to blue when the alliance is unknown. */
    public static boolean isRedTeam() {
        var alliance = DriverStation.getAlliance();
        if (alliance.isPresent()) {
            return alliance.get() == DriverStation.Alliance.Red;
        }
        return false;
    }

    /** @return {@code true} if the given position is inside our alliance zone. */
    public static boolean isInAllianceSide(Pose2d pose) {
        return isRedTeam() ? pose.getX() > redAlliance : pose.getX() < blueAlliance;
    }
}
