// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.io.IOException;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Scanner;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.util.PhoenixSignals;
import frc.robot.util.constants.TunableConstants;

/**
 * Runs tasks on Roborio in this file.
 */
public class Robot extends LoggedRobot {
    private RobotContainer robotContainer;

    /**
     * Robnot Run type
     */
    public static enum RobotRunType {
        /** Real Robot. */
        kReal,
        /** Simulation runtime. */
        kSimulation,
        /** Replay runtime. */
        kReplay;
    }

    public RobotRunType robotRunType = RobotRunType.kReal;
    private Timer gcTimer = new Timer();

    // private Ultrasonic ultrasonic = new Ultrasonic();
    /**
     * This function is run when the robot is first started up and should be used for any
     * initialization code.
     */
    @Override
    public void robotInit() {
        // Record metadata
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        switch (BuildConstants.DIRTY) {
            case 0:
                Logger.recordMetadata("GitDirty", "All changes committed");
                break;
            case 1:
                Logger.recordMetadata("GitDirty", "Uncommitted changes");
                break;
            default:
                Logger.recordMetadata("GitDirty", "Unknown");
                break;
        }

        if (isReal()) {
            Logger.addDataReceiver(new WPILOGWriter("/media/sda1")); // Log to a USB stick
            Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
            // new PowerDistribution(1, ModuleType.kRev); // Enables power distribution logging
            setUseTiming(true);
            robotRunType = RobotRunType.kReal;
        } else {
            String logPath = findReplayLog();
            if (logPath == null) {
                Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
                setUseTiming(true);
                robotRunType = RobotRunType.kSimulation;
            } else {
                // (or prompt the user)
                Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
                Logger
                    .addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
                // Save outputs to a new log
                setUseTiming(false); // Run as fast as possible
                robotRunType = RobotRunType.kReplay;

            }
        }
        // Logger.disableDeterministicTimestamps() // See "Deterministic Timestamps" in the
        // "Understanding Data Flow" page
        Logger.start(); // Start logging! No more data receivers, replay sources, or metadata values

        // Instantiate our RobotContainer. This will perform all our button bindings,
        // and put our autonomous chooser on the dashboard.
        robotContainer = new RobotContainer(robotRunType);

        gcTimer.start();
    }

    @Override
    public void robotPeriodic() {
        PhoenixSignals.refreshAll();
        TunableConstants.updateAll();

        CommandScheduler.getInstance().run();

        robotContainer.periodic();

        if (gcTimer.advanceIfElapsed(5)) {
            System.gc();
        }
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void autonomousInit() {}

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void teleopInit() {}

    @Override
    public void teleopPeriodic() {}

    @Override
    public void testInit() {}

    @Override
    public void testPeriodic() {}

    @Override
    public void simulationPeriodic() {
        robotContainer.simulationPeriodic();
    }

    private static final String environmentVariable = "AKIT_LOG_PATH";
    private static final String advantageScopeFileName = "akit-log-path.txt";

    /**
     * Finds the path to a log file for replay, using the following priorities: 1. The value of the
     * "AKIT_LOG_PATH" environment variable, if set 2. The file currently open in AdvantageScope, if
     * available 3. The result of the prompt displayed to the user
     */
    public static String findReplayLog() {
        // Read environment variables
        String envPath = System.getenv(environmentVariable);
        if (envPath != null) {
            System.out.println("Using log from " + environmentVariable
                + " environment variable - \"" + envPath + "\"");
            return envPath;
        }

        // Read file from AdvantageScope
        Path advantageScopeTempPath =
            Paths.get(System.getProperty("java.io.tmpdir"), advantageScopeFileName);
        String advantageScopeLogPath = null;
        try (Scanner fileScanner = new Scanner(advantageScopeTempPath)) {
            advantageScopeLogPath = fileScanner.nextLine();
        } catch (IOException e) {
            System.out.println("Something went wrong");
        }
        if (advantageScopeLogPath != null) {
            System.out.println("Using log from AdvantageScope - \"" + advantageScopeLogPath + "\"");
            return advantageScopeLogPath;
        }
        return null;
    }
}
