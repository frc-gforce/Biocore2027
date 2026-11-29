// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;

/**
 * Factory methods for our autonomous routines.
 * <br>
 * The paths are loaded from {@code src/main/deploy/pathplanner/paths}.
 * The commands passed in are wrapped with {@code asProxy()} so the same command can be reused
 * in more than one auto routine.
 */
public final class Autos {

    /**
     * Bottom ramp: drive to the middle while intaking, drive back to the shooting spot, stop and shoot.
     */
    public static Command bottomRampAuto(Command shootCommand, Command intakeCommand, Command stopCommand) {
        //TODO create a new path for shooting pose
        PathPlannerPath toMiddle = loadPath("bottom-ramp to middle");
        PathPlannerPath toShoot = loadPath("bottom-ramp to shoot");

        return new SequentialCommandGroup(
                // Intake while driving; stop intaking when the path ends.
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
     * Bottom trench: drive to the middle while intaking, then drive back and shoot.
     */
    public static Command bottomTrenchAuto(Command shootCommand, Command intakeCommand) {
        //TODO create a new path for shooting pose
        PathPlannerPath toMiddle = loadPath("bottom-trench to middle");
        PathPlannerPath toShoot = loadPath("bottom-trench to shoot");

        return intakeThenShoot(toMiddle, toShoot, shootCommand, intakeCommand);
    }

    /**
     * Upper ramp: drive to the middle while intaking, then drive back and shoot.
     */
    public static Command upperRampAuto(Command shootCommand, Command intakeCommand) {
        //TODO this uses the bottom-ramp paths as-is. Should they be mirrored like in upperTrenchAuto?
        PathPlannerPath toMiddle = loadPath("bottom-ramp to middle");
        PathPlannerPath toShoot = loadPath("bottom-ramp to shoot");

        return intakeThenShoot(toMiddle, toShoot, shootCommand, intakeCommand);
    }

    /**
     * Upper trench: the bottom trench auto, mirrored to the other side of the field.
     */
    public static Command upperTrenchAuto(Command shootCommand, Command intakeCommand) {
        //TODO create a new path for shooting pose
        PathPlannerPath toMiddle = mirror(loadPath("bottom-trench to middle"));
        PathPlannerPath toShoot = mirror(loadPath("bottom-trench to shoot"));

        return intakeThenShoot(toMiddle, toShoot, shootCommand, intakeCommand);
    }

    /**
     * Middle (bottom side): open the intake while driving to the middle, shoot,
     * drive to the pickup spot and intake.
     */
    public static Command bottomTrenchToMiddle(Command shootCommand, Command intakeCommand, Command openIntakeCommand) {
        PathPlannerPath toMiddle = loadPath("trench to middle");
        PathPlannerPath toPickup = loadPath("middle to pickup");

        return trenchToMiddle(toMiddle, toPickup, shootCommand, intakeCommand, openIntakeCommand);
    }

    /**
     * Middle (upper side): open the intake while driving to the middle, shoot,
     * drive to the depot and intake. Not added to the auto chooser yet.
     */
    public static Command upperTrenchToMiddle(Command shootCommand, Command intakeCommand, Command openIntakeCommand) {
        PathPlannerPath toMiddle = mirror(loadPath("trench to middle"));
        PathPlannerPath toDepot = loadPath("upper middle to depot");

        return trenchToMiddle(toMiddle, toDepot, shootCommand, intakeCommand, openIntakeCommand);
    }

    /**
     * Intake while following the first path, then follow the second path and shoot.
     */
    private static Command intakeThenShoot(PathPlannerPath toMiddle, PathPlannerPath toShoot,
                                           Command shootCommand, Command intakeCommand) {
        return new SequentialCommandGroup(
                // Intake while driving; stop intaking when the path ends.
                new ParallelRaceGroup(
                        AutoBuilder.followPath(toMiddle),
                        intakeCommand.asProxy()
                ),
                AutoBuilder.followPath(toShoot),
                shootCommand.asProxy()
        );
    }

    /**
     * Open the intake (max 4 s) while following the first path, shoot (max 10 s),
     * follow the second path and then intake (max 10 s).
     */
    private static Command trenchToMiddle(PathPlannerPath toMiddle, PathPlannerPath toPickup,
                                          Command shootCommand, Command intakeCommand, Command openIntakeCommand) {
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
     * Loads a PathPlanner path from the deploy folder.
     *
     * @param name The path's file name (without the {@code .path} extension).
     * @return The path, or {@code null} if it could not be loaded (the error is printed).
     */
    private static PathPlannerPath loadPath(String name) {
        try {
            return PathPlannerPath.fromPathFile(name);
        } catch (Exception e) {
            e.printStackTrace();
            return null;
        }
    }

    /**
     * Mirrors a path to the other side of the field (top/bottom).
     *
     * @return The mirrored path, or {@code null} if the given path is {@code null}.
     */
    private static PathPlannerPath mirror(PathPlannerPath path) {
        return path == null ? null : path.mirrorPath();
    }

    private Autos() {
        throw new UnsupportedOperationException("This is a utility class!");
    }
}
