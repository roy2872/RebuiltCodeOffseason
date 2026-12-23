// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot;

import static edu.wpi.first.units.Units.Volts;

import com.revrobotics.util.StatusLogger;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.lib.logging.FilteredNT4Publisher;
import frc.lib.util.power.PowerManager;
import frc.lib.visualization.RobotVisualizer;
import frc.robot.canbus.CanHealth;
import frc.robot.canbus.Ports;
import org.littletonrobotics.conduit.ConduitApi;
import org.littletonrobotics.junction.AutoLogOutputManager;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedPowerDistribution;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends LoggedRobot {
  private Command autonomousCommand;
  private RobotContainer robotContainer;

  public Robot() {
    // REVLib writes its own .revlog files by default. AdvantageKit already logs everything we use,
    // so turn it off before any SPARK is created. Call StatusLogger.start() to get them back (REV
    // support may ask for one).
    StatusLogger.disableAutoLogging();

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
        Logger.recordMetadata("GitDirty", "Uncomitted changes");
        break;
      default:
        Logger.recordMetadata("GitDirty", "Unknown");
        break;
    }

    // Set up data receivers & replay source
    switch (Constants.currentMode) {
      case REAL:
        // Running on a real robot, log to a USB stick ("/U/logs")
        Logger.addDataReceiver(new WPILOGWriter("/U/logs"));
        // Logs every PDH channel's current, to see which motor draws what
        LoggedPowerDistribution.getInstance(Ports.PDH.id, ModuleType.kRev);
        // The only NT publisher: it publishes everything, except that on the field it hides the
        // visualizer (which stays in the log file). The FMS check runs every loop, since the FMS
        // usually connects after robot code starts. Adding a plain NT4Publisher too would
        // publish every value twice.
        Logger.addDataReceiver(new FilteredNT4Publisher(RobotVisualizer.mInstance.getKey()));
        // Logger.registerURCL(URCL.startExternal()); // for sysid
        break;

      case SIM:
        // Running a physics simulator, log to NT
        Logger.addDataReceiver(new NT4Publisher());
        // Logger.addDataReceiver(new WPILOGWriter());
        break;

      case REPLAY:
        // Replaying a log, set up replay source
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }
    Logger.start();

    robotContainer = new RobotContainer();

    SmartDashboard.putData(CommandScheduler.getInstance());
  }

  @Override
  public void robotInit() {
    AutoLogOutputManager.addObject(RobotState.mInstance);
    RobotController.setBrownoutVoltage(Volts.of(5.5));
    if (Constants.currentMode == Constants.Mode.REAL) {
      // The PDH is owned by LoggedPowerDistribution, so read its logged total current instead of
      // opening it again
      PowerManager.mInstance.useTotalCurrentSupplier(ConduitApi.getInstance()::getPDPTotalCurrent);
    }
    SmartDashboard.putData(
        "Intake Force Home and Zero", SuperStructure.mInstance.intakeForceHomeCommand());

    if (Constants.currentMode != Constants.Mode.REPLAY) {
      // Serves elastic-layout.json to Elastic: File > Load Layout From Robot
      WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
    }

    for (Sendable sendable : Constants.LOGGED_SENDABLES) {
      SmartDashboard.putData(sendable);
    }
  }

  /** This function is called periodically during all modes. */
  @Override
  public void robotPeriodic() {
    robotContainer.updateSimulationInputs();
    CommandScheduler.getInstance().run();
    robotContainer.periodic();
    PowerManager.mInstance.periodic();
    // After the subsystems, so it sees this loop's connection states
    CanHealth.mInstance.periodic();

    // Return to non-RT thread priority (do not modify the first argument)
    // Threads.setCurrentThreadPriority(false, 10);
  }

  /** This function is called once when the robot is disabled. */
  @Override
  public void disabledInit() {
    robotContainer.resetSimulation();
  }

  /** This function is called periodically when disabled. */
  @Override
  public void disabledPeriodic() {}

  /** This autonomous runs the autonomous command selected by your {@link RobotContainer} class. */
  @Override
  public void autonomousInit() {
    autonomousCommand = robotContainer.getAutonomousCommand();

    // schedule the autonomous command (example)
    if (autonomousCommand != null) {
      autonomousCommand.schedule();
    }

    robotContainer.autonomousInit();
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {}

  /** This function is called once when teleop is enabled. */
  @Override
  public void teleopInit() {
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
    robotContainer.teleopInit();
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {}

  /** This function is called once when test mode is enabled. */
  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode, then runs the pit self test
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().schedule(robotContainer.getSelfTestCommand());
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {}

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {}

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
    robotContainer.updateSimulation();
  }
}
