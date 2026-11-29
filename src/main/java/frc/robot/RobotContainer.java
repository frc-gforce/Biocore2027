// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.*;
import frc.robot.controller.FlightSimulatorController;
import frc.robot.motors.Motors;
import frc.robot.motors.PID;
import frc.robot.motors.SparkMaxMotor;
import frc.robot.motors.TalonFXMotor;
import frc.robot.subsystems.backintake.BackIntake;
import frc.robot.subsystems.feed.Feed;
import frc.robot.subsystems.intakexshooter.IntakeXShooter;
import frc.robot.subsystems.swervedrive.SwerveDriveSubsystem;
import frc.robot.utils.*;
import swervelib.SwerveInputStream;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
    //<editor-fold desc="Subsystems">
    private final SwerveDriveSubsystem swerveDrive;
    private final IntakeXShooter intakeXShooter;
    private final Feed feed;
    private final BackIntake backIntake;
    //</editor-fold>

    //<editor-fold desc="Motors">
    private final TalonFXMotor shootMotor;
    private final SparkMaxMotor feedMotor;
    private final TalonFXMotor conveyorMotor;

    /** Rollers that pull balls into the back intake. */
    private final TalonFXMotor rightIntakeMotor;
    private final TalonFXMotor leftIntakeMotor;

    /** Motors that open (lower) and close (raise) the back intake. */
    private final TalonFXMotor openIntakeMotorLeft;
    private final TalonFXMotor openIntakeMotorRight;
    //</editor-fold>

    private final FlightSimulatorController driverController =
            new FlightSimulatorController(OperatorConstants.DRIVER_CONTROLLER_PORT);

    /** Joystick input for the swerve drive (field oriented, with deadband). */
    private final SwerveInputStream driveAngularInput;

    /** Dashboard chooser for picking the autonomous routine. */
    private final SendableChooser<Command> autoChooser;

    /**
     * The container for the robot. Contains subsystems, OI devices, and commands.
     */
    public RobotContainer() {
        //<editor-fold desc="Motors creation">
        shootMotor = MotorFactory.createTalonFXMotor(Motors.SHOOT);
        shootMotor.setPID(new PID(
                0.45, // kP
                0,    // kI
                0,    // kD
                0,    // kS
                0.12, // kV
                0,    // kA
                0     // kG
        ));
        feedMotor = MotorFactory.createSparkMotor(Motors.FEED);
        conveyorMotor = MotorFactory.createTalonFXMotor(Motors.CONVEYOR_LEFT);

        rightIntakeMotor = MotorFactory.createTalonFXMotor(Motors.BACK_RIGHT_INTAKE);
        leftIntakeMotor = MotorFactory.createTalonFXMotor(Motors.BACK_LEFT_INTAKE);
        openIntakeMotorLeft = MotorFactory.createTalonFXMotor(Motors.OPEN_INTAKE_LEFT);
        openIntakeMotorRight = MotorFactory.createTalonFXMotor(Motors.OPEN_INTAKE_RIGHT);
        //</editor-fold>

        //<editor-fold desc="Default motors configs">
        //TODO put this in a more convenient place
        // Brake: the intake arm holds its position when the motors stop.
        openIntakeMotorLeft.setBreak(true);
        openIntakeMotorRight.setBreak(true);
        // Coast: the shooter and feed spin down freely.
        shootMotor.setBreak(false);
        feedMotor.setBreak(false);
        //</editor-fold>

        //<editor-fold desc="Subsystems creation">
        intakeXShooter = new IntakeXShooter(
                IntakeXShooterConstantsFactory.createIntakeXShooterConstants(),
                shootMotor
        );
        feed = new Feed(FeedConstantsFactory.createConstants(), feedMotor, conveyorMotor);

        backIntake = new BackIntake(
                BackIntakeConstantsFactory.createConstants(),
                leftIntakeMotor,
                rightIntakeMotor,
                openIntakeMotorLeft,
                openIntakeMotorRight
        );

        swerveDrive = new SwerveDriveSubsystem();
        //</editor-fold>

        // The joystick axes are inverted so pushing forward drives forward.
        driveAngularInput = SwerveInputStream.of(swerveDrive.getSwerveDrive(),
                        () -> driverController.getJoystickX() * -1,
                        () -> driverController.getJoystickY() * -1)
                .withControllerRotationAxis(() -> driverController.getRotate() * -1)
                .deadband(0.1)
                .allianceRelativeControl(true);
        swerveDrive.setDefaultCommand(swerveDrive.driveFieldOriented(driveAngularInput));

        autoChooser = AutoBuilder.buildAutoChooser();
        loadAutos();
        configureBindings();
    }

    /**
     * Registers the PathPlanner named commands and adds our autonomous routines to the dashboard chooser.
     */
    private void loadAutos() {
        // Commands that can be called by name from PathPlanner autos.
        NamedCommands.registerCommand("OpenIntake", openIntakeCommand().withTimeout(4));
        NamedCommands.registerCommand("Shoot", shootCommand());

        // Aims at the hub, but only when the robot is inside our alliance zone.
        Command autonomousShootCommand = GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                aimCommand().onlyIf(() -> FieldUtils.isInAllianceSide(swerveDrive.getPose())),
                "Auto Shoot Command");

        autoChooser.addOption("Bottom Ramp", Autos.bottomRampAuto(autonomousShootCommand, backIntakeCommand(), swerveDrive.stop()));
        autoChooser.addOption("Bottom Trench", Autos.bottomTrenchAuto(autonomousShootCommand, backIntakeCommand()));
        autoChooser.addOption("Upper Ramp", Autos.upperRampAuto(autonomousShootCommand, backIntakeCommand()));
        autoChooser.addOption("Upper Trench", Autos.upperTrenchAuto(autonomousShootCommand, backIntakeCommand()));
        autoChooser.addOption("Middle", Autos.bottomTrenchToMiddle(autonomousShootCommand, backIntakeCommand(), openIntakeCommand()));

        SmartDashboard.putData("Auto", autoChooser);
    }

    /**
     * Connects the driver's controller to commands.
     * <ul>
     *     <li>Throttle forward - shoot</li>
     *     <li>Throttle backward - run the back intake</li>
     *     <li>F1 / X - close the intake</li>
     *     <li>F2 - empty the container (spit balls out)</li>
     *     <li>A - open the intake</li>
     *     <li>B - shoot</li>
     * </ul>
     */
    private void configureBindings() {
        // The throttle axis is inverted, so we multiply by -1 to make "forward" positive.
        new Trigger(() -> driverController.getThrottle() * -1 > OperatorConstants.THROTTLE_THRESHOLD)
                .whileTrue(shootCommand());
        new Trigger(() -> driverController.getThrottle() * -1 < -OperatorConstants.THROTTLE_THRESHOLD)
                .whileTrue(backIntakeCommand());

        driverController.f1().whileTrue(closeIntakeCommand());
        driverController.f2().whileTrue(emptyCommand());
        driverController.x().whileTrue(closeIntakeCommand());
        driverController.a().whileTrue(openIntakeCommand());
        driverController.b().whileTrue(shootCommand());

        //TODO add a button that resets the gyro to zero
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }

    //<editor-fold desc="Commands creation">
    // Each method creates a new command and wraps it so the subsystems log which command is running.

    /** Spins the shooter to the right speed for the distance to the hub and feeds balls into it. */
    private Command shootCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new ShootCommand(intakeXShooter, feed, () -> swerveDrive.getPose().getTranslation(), FieldUtils::getHubPose),
                "Shoot Command"
        );
    }

    /** Drives slowly while aiming at the hub and shooting. Not bound to a button yet. */
    private Command shootOnTheMoveCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new ShootOnTheMoveCommand(swerveDrive, intakeXShooter, feed, driveAngularInput),
                "Shoot on the move Command"
        );
    }

    /** Runs the back intake rollers. */
    private Command backIntakeCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new BackIntakeCommand(backIntake),
                "Back Intake Command"
        );
    }

    /** Lowers the back intake. */
    private Command openIntakeCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new OpenIntakeCommand(backIntake, feed),
                "Open Intake Command"
        );
    }

    /** Raises the back intake. */
    private Command closeIntakeCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new CloseIntakeCommand(backIntake),
                "Close Intake Command"
        );
    }

    /** Turns the robot in place until it faces the hub. */
    private Command aimCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new AimAtHubCommand(swerveDrive),
                "Aim Command"
        );
    }

    /** Pushes the balls back out of the robot through the intake. */
    private Command emptyCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new EmptyingContainer(feed, backIntake),
                "Empty Container Command"
        );
    }
    //</editor-fold>
}
