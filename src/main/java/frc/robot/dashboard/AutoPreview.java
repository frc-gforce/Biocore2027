package frc.robot.dashboard;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

/**
 * Knows which PathPlanner paths each auto drives, so the dashboard can draw the selected auto on
 * the field and check that the robot is placed on its starting position before the match.
 * <p>
 * Autos from {@code deploy/pathplanner/autos} are added automatically. Autos built in code
 * ({@code Autos.java}) must be registered with {@link #register(String, String...)}.
 */
public final class AutoPreview {
    /** Add this to a path name to mirror it (top/bottom), like {@code loadPath(name, true)} in Autos.java. */
    public static final String MIRROR = "@mirror";

    private final Map<String, List<PathPlannerPath>> autos = new HashMap<>();

    /** Loads every PathPlanner .auto file. */
    public AutoPreview() {
        try {
            for (String name : AutoBuilder.getAllAutoNames()) {
                try {
                    autos.put(name, PathPlannerAuto.getPathGroupFromAutoFile(name));
                } catch (Exception e) {
                    System.err.println("[AutoPreview] Could not load auto '" + name + "': " + e.getMessage());
                }
            }
        } catch (Exception e) {
            System.err.println("[AutoPreview] Could not list autos: " + e.getMessage());
        }
    }

    /**
     * Registers an auto built in code.
     *
     * @param autoName  the name used in the auto chooser
     * @param pathNames the paths it drives, in order. Add {@link #MIRROR} to mirror a path.
     */
    public void register(String autoName, String... pathNames) {
        List<PathPlannerPath> paths = new ArrayList<>();
        for (String spec : pathNames) {
            boolean mirror = spec.endsWith(MIRROR);
            String name = mirror ? spec.substring(0, spec.length() - MIRROR.length()) : spec;
            try {
                PathPlannerPath path = PathPlannerPath.fromPathFile(name);
                paths.add(mirror ? path.mirrorPath() : path);
            } catch (Exception e) {
                System.err.println("[AutoPreview] Could not load path '" + name + "': " + e.getMessage());
            }
        }
        autos.put(autoName, paths);
    }

    /** All poses along the auto, flipped to the red side when {@code red}. Empty if unknown. */
    public List<Pose2d> getPoses(String autoName, boolean red) {
        List<Pose2d> poses = new ArrayList<>();
        for (PathPlannerPath path : autos.getOrDefault(autoName, List.of())) {
            poses.addAll((red ? path.flipPath() : path).getPathPoses());
        }
        return poses;
    }

    /** Where the robot should be placed for this auto, flipped to the red side when {@code red}. */
    public Optional<Pose2d> getStartPose(String autoName, boolean red) {
        List<PathPlannerPath> paths = autos.getOrDefault(autoName, List.of());
        if (paths.isEmpty()) {
            return Optional.empty();
        }
        PathPlannerPath first = red ? paths.get(0).flipPath() : paths.get(0);
        return Optional.of(first.getStartingHolonomicPose().orElse(first.getStartingDifferentialPose()));
    }
}
