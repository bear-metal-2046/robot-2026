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

import edu.wpi.first.apriltag.AprilTagFieldLayout.OriginPosition;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.CommandLogger;
import org.tahomarobotics.robot.util.PerformanceMonitor;
import org.tahomarobotics.robot.util.Identity;
import org.tahomarobotics.robot.util.WatchDog;
import static org.tahomarobotics.robot.vision.VisionConstants.APRIL_TAG_LAYOUT;

public class Robot extends LoggedRobot {

    private final RobotContainer robotContainer;
    private Command autoCommand;

    private static final int SUB_FRAMES_PER_FRAME = 10;
    private int subFrame = SUB_FRAMES_PER_FRAME - 1;

    private boolean autoExecutionWarmed = false;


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
            Logger.addDataReceiver(new WPILOGWriter("/home/lvuser/alogs" ));
        }

        Logger.start();

        // logs the duration of commands that finish or get interrupted
        CommandLogger.install();
    }

    @Override
    public void robotInit() {
        robotContainer.chassis.init();
        WebServer.start(5800, Filesystem.getDeployDirectory().getAbsolutePath());

        APRIL_TAG_LAYOUT.setOrigin(OriginPosition.kBlueAllianceWallRightSide);

        autoCommand = robotContainer.auto.getAutonomousCommand();
        robotContainer.auto.warmupTrajectories();

        robotContainer.auto.firstPathChooser.onChange(path -> refreshAutoCommand());
        robotContainer.auto.secondPathChooser.onChange(path -> refreshAutoCommand());
        robotContainer.auto.thirdPathChooser.onChange(path -> refreshAutoCommand());
        robotContainer.auto.sideChooser.onChange(side -> refreshAutoCommand());}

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
        if (autoCommand == null) autoCommand = robotContainer.auto.getAutonomousCommand();
        if (autoCommand != null) {
            CommandScheduler.getInstance().schedule(autoCommand);
        }
    }

    @Override
    public void autonomousExit() {
        autoCommand.cancel();
    }

    @Override
    public void autonomousPeriodic() {
        // no need for this other than removing console printouts
    }

    @Override
    public void disabledInit() {
        robotContainer.oi.exitTestMode();
        
        CommandScheduler.getInstance().schedule(robotContainer.auto.autonInitCommand);

        if (!autoExecutionWarmed) {
            if (autoCommand != null) {
                // Warm up command graph/pathplanner internals
                CommandScheduler.getInstance().schedule(autoCommand);
                CommandScheduler.getInstance().cancel(autoCommand);
            }
            autoExecutionWarmed = true;
        }
    }

    @Override
    public void teleopPeriodic() {
        // no need for this other than removing console printouts
    }

    @Override
    public void disabledPeriodic() {
        // no need for this other than removing console printouts
    }


    @Override
    public void simulationInit() {
        robotContainer.simulation.resetFieldForAuto();
    }

    @Override
    public void simulationPeriodic() {
        if (subFrame == 0) {
            PerformanceMonitor.logExecutionTime("Simulation/Total", () -> {
                robotContainer.simulation.simulationPeriodic(subFrame);
            });
        } else {
            robotContainer.simulation.simulationPeriodic(subFrame);
        }
    }

    @Override
    public void testInit() {
        robotContainer.oi.enterTestMode();
    }

    @Override
    public void close() {
        super.close();
        robotContainer.close();
    }

    private void refreshAutoCommand() {
         autoCommand = robotContainer.auto.getAutonomousCommand();
         robotContainer.auto.resetStartingPosition();
         robotContainer.auto.warmupTrajectories();
         }

    public static void main(String... args) {
        // Determine which robot this code is running on before any configs are built.
        org.tinylog.Logger.info("Selected RobotIdentity: {}", Identity.getIdentity());

        // start this class or restart if something bad happened
        RobotBase.startRobot(Robot::new);
    }



}
