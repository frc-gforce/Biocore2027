// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.ExampleSubsystem;


/**
 * Autonomous routines built in code from PathPlanner paths.
 * <p>
 * Paths are loaded by name from {@code src/main/deploy/pathplanner/paths}.
 * The commands passed in (shoot, intake...) are run with {@code asProxy()} so the same
 * command object can be shared between several autos without WPILib complaining that it
 * is already part of another command group.
 */
public final class Autos {
    /**
     * Example static factory for an autonomous command (WPILib template, not used).
     */
    public static Command exampleAuto(ExampleSubsystem subsystem) {
        return Commands.sequence(subsystem.exampleMethodCommand(), new ExampleCommand(subsystem));
    }

    /**
     * Start at the bottom ramp: drive to the middle of the field while intaking,
     * drive back to the shooting position, stop, then shoot.
     */
    public static Command bottomRampAuto(Command shootCommand, Command intakeCommand, Command stopCommand) {
        PathPlannerPath toMiddle = loadPath("bottom-ramp to middle", false);
        // TODO create a new path for shooting pose
        PathPlannerPath toShoot = loadPath("bottom-ramp to shoot", false);

        return new SequentialCommandGroup(
                // Intake until the path to the middle is finished.
                new ParallelRaceGroup(
                        AutoBuilder.followPath(toMiddle),
                        intakeCommand.asProxy()
                ),
                AutoBuilder.followPath(toShoot),
                stopCommand,
                shootCommand.asProxy()
        );
    }

    /**
     * Start at the bottom trench: drive to the middle while intaking, drive back to shoot, then shoot.
     */
    public static Command bottomTrenchAuto(Command shootCommand, Command intakeCommand) {
        PathPlannerPath toMiddle = loadPath("bottom-trench to middle", false);
        // TODO create a new path for shooting pose
        PathPlannerPath toShoot = loadPath("bottom-trench to shoot", false);

        return new SequentialCommandGroup(
                new ParallelRaceGroup(
                        AutoBuilder.followPath(toMiddle),
                        intakeCommand.asProxy()
                ),
                AutoBuilder.followPath(toShoot),
                shootCommand.asProxy()
        );
    }

    /**
     * Start at the upper ramp: drive to the middle while intaking, drive back to shoot, then shoot.
     * <p>
     * NOTE: this currently uses the bottom-ramp paths without mirroring them
     * (unlike {@link #upperTrenchAuto}), so it drives exactly like {@link #bottomRampAuto}.
     */
    public static Command upperRampAuto(Command shootCommand, Command intakeCommand) {
        PathPlannerPath toMiddle = loadPath("bottom-ramp to middle", false);
        // TODO create a new path for shooting pose
        PathPlannerPath toShoot = loadPath("bottom-ramp to shoot", false);

        return new SequentialCommandGroup(
                new ParallelRaceGroup(
                        AutoBuilder.followPath(toMiddle),
                        intakeCommand.asProxy()
                ),
                AutoBuilder.followPath(toShoot),
                shootCommand.asProxy()
        );
    }

    /**
     * Start at the upper trench: the bottom-trench auto mirrored to the other side of the field.
     */
    public static Command upperTrenchAuto(Command shootCommand, Command intakeCommand) {
        PathPlannerPath toMiddle = loadPath("bottom-trench to middle", true);
        // TODO create a new path for shooting pose
        PathPlannerPath toShoot = loadPath("bottom-trench to shoot", true);

        return new SequentialCommandGroup(
                new ParallelRaceGroup(
                        AutoBuilder.followPath(toMiddle),
                        intakeCommand.asProxy()
                ),
                AutoBuilder.followPath(toShoot),
                shootCommand.asProxy()
        );
    }

    /**
     * Start at the bottom trench: open the intake while driving to the middle, shoot,
     * drive to the pickup spot, then intake.
     */
    public static Command bottomTrenchToMiddle(Command shootCommand, Command intakeCommand, Command openIntakeCommand) {
        PathPlannerPath toMiddle = loadPath("trench to middle", false);
        PathPlannerPath toPickup = loadPath("middle to pickup", false);

        return new SequentialCommandGroup(
                new ParallelRaceGroup(
                        openIntakeCommand.asProxy().withTimeout(4),
                        AutoBuilder.followPath(toMiddle)
                ),
                shootCommand.asProxy().withTimeout(10),
                AutoBuilder.followPath(toPickup),
                intakeCommand.asProxy().withTimeout(10)
        );
    }

    /**
     * Start at the upper trench: open the intake while driving to the middle (mirrored path), shoot,
     * drive to the depot, then intake. Not added to the auto chooser right now.
     */
    public static Command upperTrenchToMiddle(Command shootCommand, Command intakeCommand, Command openIntakeCommand) {
        PathPlannerPath toMiddle = loadPath("trench to middle", true);
        PathPlannerPath toDepot = loadPath("upper middle to depot", false);

        return new SequentialCommandGroup(
                new ParallelRaceGroup(
                        openIntakeCommand.asProxy().withTimeout(4),
                        AutoBuilder.followPath(toMiddle)
                ),
                shootCommand.asProxy().withTimeout(10),
                AutoBuilder.followPath(toDepot),
                intakeCommand.asProxy().withTimeout(10)
        );
    }

    /**
     * Loads a PathPlanner path file.
     *
     * @param name   the path name, as shown in the PathPlanner GUI (without ".path")
     * @param mirror {@code true} to mirror the path to the other side of the field (top/bottom)
     * @return the path, or {@code null} if it could not be loaded (the error is printed)
     */
    private static PathPlannerPath loadPath(String name, boolean mirror) {
        try {
            PathPlannerPath path = PathPlannerPath.fromPathFile(name);
            return mirror ? path.mirrorPath() : path;
        } catch (Exception e) {
            e.printStackTrace();
            return null;
        }
    }

    private Autos() {
        throw new UnsupportedOperationException("This is a utility class!");
    }
}
