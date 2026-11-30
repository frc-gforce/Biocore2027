// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.revrobotics.util.StatusLogger;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;


/**
 * The main robot class. WPILib calls the methods here automatically for each robot mode
 * (disabled, autonomous, teleop, test).
 * <p>
 * We extend {@link LoggedRobot} (AdvantageKit) instead of {@code TimedRobot} so that everything
 * recorded with {@link Logger} is saved to a log file and published to NetworkTables.
 * <p>
 * Almost all robot logic lives in {@link RobotContainer}; this class only handles logging setup,
 * running the command scheduler, and starting/stopping the autonomous command.
 */
public class Robot extends LoggedRobot
{
    /** The autonomous routine picked on the dashboard. Saved so we can cancel it when teleop starts. */
    private Command autonomousCommand;

    private final RobotContainer robotContainer;

    /**
     * Runs once when the robot code starts. Creates the {@link RobotContainer}, which builds all
     * subsystems, binds the controller buttons and puts the autonomous chooser on the dashboard.
     */
    public Robot()
    {
        robotContainer = new RobotContainer();
    }

    @Override
    public void robotInit() {
        // Turn off the vendors' own automatic logging (REV and CTRE). AdvantageKit logs what we need.
        StatusLogger.disableAutoLogging();
        SignalLogger.enableAutoLogging(false);

        // AdvantageKit setup: write logs to the USB stick on the roboRIO and publish live to NetworkTables.
        Logger.recordMetadata("BaseRobot", "MyRobot");
        Logger.addDataReceiver(new WPILOGWriter("/media/sda1/logs/"));
        Logger.addDataReceiver(new NT4Publisher());
        Logger.start();

        // Dashboard value used by DriveArcadeCommand to limit the drive power (in percent).
        if (!SmartDashboard.getEntry("Drive Power %").exists()) {
            SmartDashboard.setDefaultNumber("Drive Power %", 100.0);
        }
    }

    /**
     * Called every 20 ms in every mode. Runs the command scheduler, which polls the buttons,
     * runs the scheduled commands and calls every subsystem's periodic() method.
     * The command-based framework does nothing without this call.
     */
    @Override
    public void robotPeriodic()
    {
        super.robotPeriodic();
        CommandScheduler.getInstance().run();
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    /** Starts the autonomous routine that was selected in the "Auto" chooser on the dashboard. */
    @Override
    public void autonomousInit()
    {
        autonomousCommand = robotContainer.getAutonomousCommand();

        if (autonomousCommand != null)
        {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void teleopInit()
    {
        // Stop everything that was still running from autonomous so the driver starts with a clean robot.
        // Default commands (like the swerve drive command) are scheduled again automatically.
        CommandScheduler.getInstance().cancelAll();

        if (autonomousCommand != null)
        {
            autonomousCommand.cancel();
        }
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void testInit()
    {
        // Cancels all running commands at the start of test mode.
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void simulationInit() {}

    @Override
    public void simulationPeriodic() {}
}
