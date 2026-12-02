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
import frc.robot.dashboard.AutoPreview;
import frc.robot.dashboard.GForceDashboard;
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
 * Builds the whole robot: creates the motors and subsystems, binds controller buttons to commands
 * and sets up the autonomous routines.
 * <p>
 * Robot behaviour is defined here in a "declarative" way (which button runs which command),
 * while {@link Robot} only runs the scheduler.
 */
public class RobotContainer {
    //<editor-fold desc="Subsystems">
    private final IntakeXShooter intakeXShooter;
    private final Feed feed;
    private final SwerveDriveSubsystem swerveDrive;
    private final BackIntake backIntake;
    //</editor-fold>

    /** The driver uses a flight-simulator style joystick (see {@link FlightSimulatorController}). */
    private final FlightSimulatorController driverController = new FlightSimulatorController(OperatorConstants.DRIVER_CONTROLLER_PORT);

    /** Autonomous routine chooser shown on the dashboard as "Auto". */
    private SendableChooser<Command> autoChooser;
    /** Paths of every auto, used by the dashboard to draw the selected auto on the field. */
    private final AutoPreview autoPreview;
    /** Publishes the data for the G-Force Elastic dashboard. */
    private final GForceDashboard dashboard;

    //<editor-fold desc="Motors">
    private final TalonFXMotor shootMotor;
    private final SparkMaxMotor feedMotor;
    private final SparkMaxMotor conveyorMotor;

    private final TalonFXMotor rightIntakeMotor;
    private final TalonFXMotor leftIntakeMotor;
    private final TalonFXMotor openIntakeMotorLeft;
    private final TalonFXMotor openIntakeMotorRight;
    //</editor-fold>

    /**
     * Joystick input for the swerve drive (field oriented, alliance relative).
     * Shared with {@link ShootOnTheMoveCommand}, which adds auto-aim on top of it.
     */
    private final SwerveInputStream driveAngularInput;

    /**
     * Creates the motors, subsystems, autonomous routines and button bindings.
     */
    public RobotContainer() {
        //<editor-fold desc="Motors creation">
        // Shooter flywheel, controlled by velocity (RPM) with the PID/feedforward values below.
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
        // TODO the conveyor is being changed to two motors on the "conveyor" branch.
        conveyorMotor = MotorFactory.createSparkMotor(Motors.CONVEYOR_LEFT);

        rightIntakeMotor = MotorFactory.createTalonFXMotor(Motors.BACK_RIGHT_INTAKE);
        leftIntakeMotor = MotorFactory.createTalonFXMotor(Motors.BACK_LEFT_INTAKE);
        openIntakeMotorLeft = MotorFactory.createTalonFXMotor(Motors.OPEN_INTAKE_LEFT);
        openIntakeMotorRight = MotorFactory.createTalonFXMotor(Motors.OPEN_INTAKE_RIGHT);
        //</editor-fold>

        //<editor-fold desc="Default motors configs">
        // Brake so the intake arm holds its position when the motors stop.
        openIntakeMotorLeft.setBreak(true);
        openIntakeMotorRight.setBreak(true);
        // Coast so the flywheel and feed spin down freely instead of stopping hard.
        shootMotor.setBreak(false);
        feedMotor.setBreak(false);
        //</editor-fold>

        //<editor-fold desc="Subsystems creation">
        intakeXShooter = new IntakeXShooter(
                IntakeXShooterConstantsFactory.createIntakeXShooterConstants(),
                shootMotor,
                0.5,
                0.05
        );
        feed = new Feed(FeedConstantsFactory.createConstants(), feedMotor, conveyorMotor);

        backIntake = new BackIntake(
                BackIntakeConstantsFactory.createConstants(),
                leftIntakeMotor,
                rightIntakeMotor,
                openIntakeMotorLeft,
                openIntakeMotorRight
        );

        // The swerve drive also configures PathPlanner's AutoBuilder, so it must exist before loadAutos().
        swerveDrive = new SwerveDriveSubsystem();
        //</editor-fold>

        // Joystick -> swerve speeds. Axes are multiplied by -1 so pushing the stick forward drives forward.
        driveAngularInput = SwerveInputStream.of(swerveDrive.getSwerveDrive(),
                        () -> driverController.getJoystickX() * -1,
                        () -> driverController.getJoystickY() * -1)
                .withControllerRotationAxis(() -> driverController.getRotate() * -1)
                .deadband(0.1)
                .allianceRelativeControl(true);
        // Drive with the joystick whenever no other command is using the swerve drive.
        swerveDrive.setDefaultCommand(swerveDrive.driveFieldOriented(driveAngularInput));

        autoPreview = new AutoPreview();
        loadAutos();
        configureBindings();

        // Everything the G-Force Elastic dashboard shows (shifts, shooter, motors, auto preview, checklist).
        dashboard = new GForceDashboard(swerveDrive, intakeXShooter::getCurrentSpeed, autoPreview);
        dashboard.addMotor("Shooter", shootMotor.getMotor());
        dashboard.addMotor("Feed", feedMotor.getMotor());
        dashboard.addMotor("Conveyor", conveyorMotor.getMotor());
        dashboard.addMotor("Intake Left", leftIntakeMotor.getMotor());
        dashboard.addMotor("Intake Right", rightIntakeMotor.getMotor());
        dashboard.addMotor("Intake Arm Left", openIntakeMotorLeft.getMotor());
        dashboard.addMotor("Intake Arm Right", openIntakeMotorRight.getMotor());
    }

    /**
     * Registers the named commands used inside PathPlanner autos and builds the "Auto" chooser
     * on the dashboard.
     */
    private void loadAutos() {
        // Names here must match the event/command names used in the PathPlanner GUI.
        NamedCommands.registerCommand("OpenIntake", openIntakeCommand().withTimeout(4));
        NamedCommands.registerCommand("Shoot", shootCommand());

        // Adds every .auto file from deploy/pathplanner/autos to the chooser.
        autoChooser = AutoBuilder.buildAutoChooser();

        // Our own autos (built in code in Autos.java). The "shoot" step only aims at the hub,
        // and only when the robot is on its own alliance side of the field.
        Command autonomousShootCommand = GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                aimCommand().onlyIf(() -> FieldUtils.isInAllianceSide(swerveDrive.getPose())),
                "Auto Shoot Command");
        autoChooser.addOption("Bottom Ramp", Autos.bottomRampAuto(autonomousShootCommand, backIntakeCommand(), swerveDrive.stop()));
        autoChooser.addOption("Bottom Trench", Autos.bottomTrenchAuto(autonomousShootCommand, backIntakeCommand()));
        autoChooser.addOption("Upper Ramp", Autos.upperRampAuto(autonomousShootCommand, backIntakeCommand()));
        autoChooser.addOption("Upper Trench", Autos.upperTrenchAuto(autonomousShootCommand, backIntakeCommand()));
        autoChooser.addOption("Middle", Autos.bottomTrenchToMiddle(autonomousShootCommand, backIntakeCommand(), openIntakeCommand()));

        // Paths each code-built auto drives (same as in Autos.java), so the dashboard can draw them.
        // Keep these in sync when you change Autos.java.
        autoPreview.register("Bottom Ramp", "bottom-ramp to middle", "bottom-ramp to shoot");
        autoPreview.register("Bottom Trench", "bottom-trench to middle", "bottom-trench to shoot");
        autoPreview.register("Upper Ramp", "bottom-ramp to middle", "bottom-ramp to shoot");
        autoPreview.register("Upper Trench", "bottom-trench to middle" + AutoPreview.MIRROR, "bottom-trench to shoot" + AutoPreview.MIRROR);
        autoPreview.register("Middle", "trench to middle", "middle to pickup");

        SmartDashboard.putData("Auto", autoChooser);
    }

    /** Publishes the G-Force dashboard data. Called every loop from {@link Robot#robotPeriodic()}. */
    public void dashboardPeriodic() {
        dashboard.periodic();
    }

    /**
     * Binds the driver's controller to commands.
     * <p>
     * {@code whileTrue} runs the command while the button is held and cancels it when released.
     */
    private void configureBindings() {
        // Throttle pushed forward: shoot while driving (auto-aims at the hub).
        new Trigger(() -> driverController.getThrottle() * -1 > OperatorConstants.throttleThreshold).whileTrue(
                shootOnTheMoveCommand()
        );
        // Throttle pulled back: run the back intake rollers.
        new Trigger(() -> driverController.getThrottle() * -1 < OperatorConstants.throttleThreshold * -1).whileTrue(
                backIntakeCommand()
        );

        driverController.f1().whileTrue(closeIntakeCommand());
        driverController.f2().whileTrue(emptyCommand());   // spit balls back out
        driverController.x().whileTrue(closeIntakeCommand());
        driverController.a().whileTrue(openIntakeCommand());

        // TODO bind a button to reset the gyro to zero.
    }

    /**
     * Gives {@link Robot} the autonomous command to run.
     *
     * @return the routine selected in the "Auto" chooser
     */
    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }

    //<editor-fold desc="Commands creation">
    // Every command is wrapped with GenericSubsystemCommandFactory so its name is logged
    // as the current command of each subsystem it uses.
    // A new command object is created on every call, because one command object can only be
    // used in one place (one button binding or one command group).

    /** Spins the shooter to the speed for the current distance and feeds when ready (robot stays where it is). */
    private Command shootCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new ShootCommand(intakeXShooter, feed, () -> swerveDrive.getPose().getTranslation(), FieldUtils::getHubPose),
                "Shoot Command"
        );
    }

    /** Drives with the joystick while turning towards the hub, and shoots when aimed and up to speed. */
    private Command shootOnTheMoveCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new ShootOnTheMoveCommand(swerveDrive, intakeXShooter, feed, driveAngularInput),
                "Shoot on the move Command"
        );
    }

    /** Intake through the shooter. Not bound to a button right now. */
    private Command intakeCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new IntakeCommand(intakeXShooter, feed),
                "Intake Command"
        );
    }

    /** Runs the back intake rollers. */
    private Command backIntakeCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new BackIntakeCommand(backIntake),
                "Back Intake Command"
        );
    }

    /** Lowers (opens) the back intake. */
    private Command openIntakeCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new OpenIntakeCommand(backIntake, feed),
                "Open Intake Command"
        );
    }

    /** Raises (closes) the back intake. */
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

    /** Runs the feed and intake backwards to empty the robot. */
    private Command emptyCommand() {
        return GenericSubsystemCommandFactory.getAsSubsystemsCommand(
                new EmptyingContainer(feed, backIntake),
                "Empty Container Command"
        );
    }
    //</editor-fold>
}
