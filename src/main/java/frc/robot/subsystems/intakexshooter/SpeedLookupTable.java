package frc.robot.subsystems.intakexshooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import frc.robot.utils.LoggedTunableNumber;

/**
 * Picks the shooter speed (RPM) from the distance to the hub.
 * <p>
 * The table holds speeds measured on the field at a few distances. For any distance in between,
 * the speed is linearly interpolated between the two closest points.
 * <p>
 * For tuning, set "/Tuning/ShootingOverride" on the dashboard to an RPM value: that speed is then
 * used for every distance. Set it back to 0 to use the table again.
 */
public class SpeedLookupTable {
    /** Distance to the hub (meters) -> shooter speed (RPM). */
    public final InterpolatingDoubleTreeMap speeds;
    /** When not 0, this RPM is used instead of the table. */
    LoggedTunableNumber shootingOverride = new LoggedTunableNumber("ShootingOverride", 0, true);

    public SpeedLookupTable() {
        speeds = new InterpolatingDoubleTreeMap();

        // distance (m), speed (RPM)

        speeds.put(1.4, 2500.0);
        speeds.put(1.98, 2700.0);
        speeds.put(2.53, 3000.0);
        speeds.put(4.95, 4350.0);
    }

    /**
     * @param distance Distance from the robot to the hub, in meters
     * @return The shooter speed in RPM
     */
    public double getSpeed(double distance) {
        if (shootingOverride.getAsDouble() == 0) {
            return speeds.get(distance);
        } else {
            return shootingOverride.getAsDouble();
        }
    }

    public double getSpeed(Pose2d robot, Translation2d hub) {
        return getSpeed(robot.getTranslation().getDistance(hub));
    }

    public double getSpeed(Translation2d robot, Translation2d hub) {
        return getSpeed(robot.getDistance(hub));
    }
}
