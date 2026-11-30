package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.GenericSubsystem;

import java.util.Collection;
import java.util.Collections;
import java.util.HashSet;
import java.util.Set;

/**
 * Base class for our commands.
 * <p>
 * Works like a normal WPILib {@link Command}, but also remembers which {@link GenericSubsystem}s it
 * requires. {@link frc.robot.utils.GenericSubsystemCommandFactory} uses that list so each subsystem
 * can log the name of the command that is currently using it.
 * <p>
 * Use {@link #addGenericRequirements} instead of {@code addRequirements} for {@link GenericSubsystem}s.
 */
public class GenericCommand extends Command {
    private final Set<GenericSubsystem> requirements = new HashSet<>();

    /**
     * Adds generic subsystems to the command's requirements.
     * @param subsystem The subsystems to add.
     */
    public final void addGenericRequirements(GenericSubsystem... subsystem) {
        super.addRequirements(subsystem);
        Collections.addAll(requirements, subsystem);
    }

    /**
     * Adds generic subsystems to the command's requirements.
     * @param subsystem The subsystems to add.
     */
    public final void addGenericRequirements(Collection<GenericSubsystem> subsystem) {
        super.addRequirements(Collections.unmodifiableCollection(subsystem));
        requirements.addAll(subsystem);
    }

    /**
     * Gets the generic subsystem requirements for this command.
     * @return An immutable set of generic subsystem requirements.
     */
    public Set<GenericSubsystem> getGenericRequirements() {
        return Set.copyOf(requirements);
    }
}
