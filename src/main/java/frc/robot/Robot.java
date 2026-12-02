// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import com.revrobotics.util.StatusLogger;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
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

        // Serves the deploy folder on port 5800 so Elastic can download elastic-layout.json
        // ("File > Load Layout from Robot").
        WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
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
        robotContainer.dashboardPeriodic();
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

    /** Fake match for testing the dashboard in simulation (see {@link #simulationInit()}). */
    private boolean simMatch = false;
    private double simMatchStart = 0;

    /**
     * Set the environment variable {@code GFORCE_SIM_MATCH=1} before {@code simulateJava} to play a
     * fake match on loop: 3 s disabled, 20 s auto, 3 s pause, 140 s teleop (red won auto).
     * {@code GFORCE_SIM_START=<seconds>} skips ahead (e.g. 40 = straight into teleop).
     */
    @Override
    public void simulationInit() {
        simMatch = "1".equals(System.getenv("GFORCE_SIM_MATCH"));
        double skip = 0;
        try {
            skip = Double.parseDouble(System.getenv().getOrDefault("GFORCE_SIM_START", "0"));
        } catch (NumberFormatException ignored) {
        }
        simMatchStart = Timer.getFPGATimestamp() - skip;
    }

    @Override
    public void simulationPeriodic() {
        if (!simMatch) {
            return;
        }
        double t = (Timer.getFPGATimestamp() - simMatchStart) % 166.0;
        boolean auto = t >= 3 && t < 23;
        boolean teleop = t >= 26;
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.setGameSpecificMessage(teleop ? "R" : "");
        DriverStationSim.setAutonomous(auto);
        DriverStationSim.setEnabled(auto || teleop);
        DriverStationSim.setMatchTime(auto ? 23 - t : teleop ? 166 - t : -1);
        DriverStationSim.notifyNewData();
    }
}
