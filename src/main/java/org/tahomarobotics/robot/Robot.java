/*
 * MIT License
 *
 * Copyright (c) 2026 Bear Metal
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
package org.tahomarobotics.robot;

import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import java.util.EnumSet;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.CommandLogger;
import org.tahomarobotics.robot.util.Identity;
import org.tahomarobotics.robot.util.PerformanceMonitor;
import org.tahomarobotics.robot.util.WatchDog;

public class Robot extends LoggedRobot {

  private final RobotContainer robotContainer;

  private Command selectedAuto;
  private Command autoCommand;
  private volatile boolean pendingAutoRefresh;
  private String builtSelectionKey;

  private static final int SUB_FRAMES_PER_FRAME = 10;
  private int subFrame = SUB_FRAMES_PER_FRAME - 1;

  Robot() {
    super(Robot.isSimulation() ? 0.002 : 0.02);

    PerformanceMonitor.registerTask("Subsystem/Total", PerformanceMonitor.PERIOD_SLOW_MS);
    if (Robot.isSimulation()) {
      PerformanceMonitor.registerTask("Simulation/Total", PerformanceMonitor.PERIOD_SLOW_MS);
    }

    Logger.addDataReceiver(new NT4Publisher());

    this.robotContainer = new RobotContainer();

    if (Robot.isSimulation()) {
      WatchDog.disableWatchdog(this);
      WatchDog.disableWatchdog(CommandScheduler.getInstance());
    } else {
      WatchDog.disableWatchdog(this);
      WatchDog.disableWatchdog(CommandScheduler.getInstance());
      // initialize AdvantageScope publishing
      Logger.addDataReceiver(new WPILOGWriter("/home/lvuser/alogs"));
    }

    Logger.start();

    // logs the duration of commands that finish or get interrupted
    CommandLogger.install();
  }

  @Override
  public void robotInit() {
    robotContainer.chassis.init();
    WebServer.start(5800, Filesystem.getDeployDirectory().getAbsolutePath());

    robotContainer.auto.firstPathChooser.onChange(path -> onAutoSelectionChanged());
    robotContainer.auto.secondPathChooser.onChange(path -> onAutoSelectionChanged());
    robotContainer.auto.thirdPathChooser.onChange(path -> onAutoSelectionChanged());
    robotContainer.auto.sideChooser.onChange(side -> onAutoSelectionChanged());

    NetworkTableInstance.getDefault()
        .addListener(
            NetworkTableInstance.getDefault()
                .getTable("SmartDashboard")
                .getEntry("Compatible Delay"),
            EnumSet.of(NetworkTableEvent.Kind.kValueAll),
            event -> onAutoSelectionChanged());

    rebuildAutoIfNeeded();
    scheduleAutoWarmup();
  }

  private void scheduleAutoWarmup() {
    PathPlannerPath warmupPath = robotContainer.auto.loadWarmupPath();

    if (warmupPath == null) {
      org.tinylog.Logger.warn("No path available to warm up autonomous with, skipping warmup");
      return;
    }

    CommandScheduler.getInstance().schedule(robotContainer.chassis.autoWarmupCommand(warmupPath));
  }

  @Override
  public void robotPeriodic() {

    // downsample high-frequency simulation updates
    if (Robot.isSimulation()) {
      subFrame = ++subFrame % SUB_FRAMES_PER_FRAME;
      if (subFrame != 0) {
        return;
      }
    }

    PerformanceMonitor.logExecutionTime("Subsystem/Total", CommandScheduler.getInstance()::run);
    AbstractSubsystem.logCurrent();
  }

  @Override
  public void autonomousInit() {
    // the auto was built and armed during disabled, so it starts on the first scheduler pass of
    // this period
    boolean armed = autoCommand != null && autoCommand.isScheduled();
    Logger.recordOutput("Auto/ArmedAtStart", armed);
    if (!armed) {
      org.tinylog.Logger.error(
          "Autonomous started with no armed auto command - auto will not run this period. "
              + "Check the disabled-phase logs.");
    }
  }

  @Override
  public void autonomousExit() {
    cancelAutoCommand();
  }

  @Override
  public void autonomousPeriodic() {
    // no need for this other than removing console printouts
  }

  @Override
  public void disabledInit() {
    robotContainer.oi.exitTestMode();

    rebuildAutoIfNeeded();
    armAutoCommand();
  }

  @Override
  public void teleopInit() {
    cancelAutoCommand();
  }

  @Override
  public void teleopPeriodic() {
    // no need for this other than removing console printouts
  }

  @Override
  public void disabledPeriodic() {
    if (pendingAutoRefresh) {
      rebuildAutoIfNeeded();
      armAutoCommand();
    }
  }

  @Override
  public void simulationInit() {
    robotContainer.simulation.resetFieldForAuto();
  }

  @Override
  public void simulationPeriodic() {
    if (subFrame == 0) {
      PerformanceMonitor.logExecutionTime(
          "Simulation/Total",
          () -> {
            robotContainer.simulation.simulationPeriodic(subFrame);
          });
    } else {
      robotContainer.simulation.simulationPeriodic(subFrame);
    }
  }

  @Override
  public void testInit() {
    cancelAutoCommand();
    robotContainer.oi.enterTestMode();
  }

  @Override
  public void close() {
    super.close();
    robotContainer.close();
  }

  private void onAutoSelectionChanged() {
    // ignore republishes of the same selection
    if (autoSelectionKey().equals(builtSelectionKey)) {
      return;
    }
    pendingAutoRefresh = true;
  }

  private String autoSelectionKey() {
    var auto = robotContainer.auto;
    return String.join(
        "|",
        String.valueOf(auto.firstPathChooser.getSelected()),
        String.valueOf(auto.secondPathChooser.getSelected()),
        String.valueOf(auto.thirdPathChooser.getSelected()),
        String.valueOf(auto.sideChooser.getSelected()),
        String.valueOf(SmartDashboard.getNumber("Compatible Delay", 0.0)));
  }

  private void cancelAutoCommand() {
    if (autoCommand != null) {
      autoCommand.cancel();
    }
  }

  /** Rebuilds the auto command tree if the selection changed since the last build */
  private void rebuildAutoIfNeeded() {
    if (!DriverStation.isDisabled()) {
      return;
    }

    if (!pendingAutoRefresh
        && selectedAuto != null
        && autoSelectionKey().equals(builtSelectionKey)) {
      return;
    }

    pendingAutoRefresh = false;
    selectedAuto = robotContainer.auto.refreshSelectedAuto();
    builtSelectionKey = autoSelectionKey();
  }

  private void armAutoCommand() {
    cancelAutoCommand();

    if (selectedAuto == null) {
      return;
    }

    autoCommand =
        Commands.waitUntil(DriverStation::isAutonomousEnabled)
            .andThen(selectedAuto.asProxy().until(() -> !DriverStation.isAutonomousEnabled()))
            .ignoringDisable(true)
            .withName("Pre-scheduled Auto");

    CommandScheduler.getInstance().schedule(autoCommand);
  }

  public static void main(String... args) {
    // Determine which robot this code is running on before any configs are built.
    org.tinylog.Logger.info("Selected RobotIdentity: {}", Identity.getIdentity());

    // start this class or restart if something bad happened
    RobotBase.startRobot(Robot::new);
  }
}
