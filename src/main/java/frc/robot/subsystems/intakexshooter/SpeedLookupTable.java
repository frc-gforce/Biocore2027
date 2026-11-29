package frc.robot.subsystems.intakexshooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import frc.robot.utils.LoggedTunableNumber;

/**
 * Picks the shooter speed (RPM) from the distance to the hub (meters).
 * <br>
 * Speeds between the measured distances are interpolated linearly.
 * For tuning, set "ShootingOverride" on the dashboard (under /Tuning) to a non-zero RPM
 * and that speed will be used instead of the table.
 */
public class SpeedLookupTable {
    /** Distance to the hub in meters -> shooter speed in RPM. Measured on the real robot. */
    private final InterpolatingDoubleTreeMap speeds = new InterpolatingDoubleTreeMap();

    /** When not 0, this speed is used instead of the table. */
    private final LoggedTunableNumber shootingOverride = new LoggedTunableNumber("ShootingOverride", 0, true);

    public SpeedLookupTable() {
        speeds.put(1.4, 2500.0);
        speeds.put(1.98, 2700.0);
        speeds.put(2.53, 3000.0);
        speeds.put(4.95, 4350.0);
    }

    /**
     * @param distance Distance to the hub in meters.
     * @return The shooter speed in RPM.
     */
    public double getSpeed(double distance) {
        if (shootingOverride.getAsDouble() == 0) {
            return speeds.get(distance);
        } else {
            return shootingOverride.getAsDouble();
        }
    }

    /**
     * @return The shooter speed in RPM for the distance between the robot and the hub.
     */
    public double getSpeed(Pose2d robot, Translation2d hub) {
        return getSpeed(robot.getTranslation().getDistance(hub));
    }

    /**
     * @return The shooter speed in RPM for the distance between the robot and the hub.
     */
    public double getSpeed(Translation2d robot, Translation2d hub) {
        return getSpeed(robot.getDistance(hub));
    }
}
