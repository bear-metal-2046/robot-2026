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

import com.pathplanner.lib.commands.PathPlannerAuto;
import org.tahomarobotics.robot.vision.Vision;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

import org.tahomarobotics.robot.chassis.Chassis;
import org.tahomarobotics.robot.sim.Arena2026Rebuilt;
import org.tahomarobotics.robot.sim.Simulation;
import org.tinylog.Logger;


/**
 * The RobotContainer declares the robot's structure: subsystems, commands and simulations.
 * All the robot's components and their relationships are declared here rather than scattered
 * throughout the codebase.
 */
public class RobotContainer implements AutoCloseable {

    // must be created first here this needs to override the instance provided
    // by since org.ironmaple.simulation.SimulatedArena.getInstance() is used
    // some of MapleSim
    private final Arena2026Rebuilt arena = Robot.isSimulation() ? Arena2026Rebuilt.getInstance() : null;

    public final Chassis chassis;
    public final Vision vision;
    
    final OI oi;
    final Simulation simulation;
    final SendableChooser<Command> autoChooser;


    public RobotContainer() {
        chassis = new Chassis();
        vision = new Vision(chassis::addVisionPositionMeasurement);
        oi = new OI(this);

        simulation = Robot.isSimulation() ? new Simulation(arena,
                chassis.getSimulation(),
                vision.getSimulation()
        ) : null;

        chassis.init();
        autoChooser = AutoBuilder.buildAutoChooser();
        Logger.info("Autochooser built!");
        autoChooser.setDefaultOption("Line Path", chassis.followPathCommand("Line Path"));
        SmartDashboard.putData("Auto Chooser", autoChooser);
        Logger.info("Autochooser published to SmartDashboard.");
    }

    @Override
    public void close() {

    }

    public Command getAutonomousCommand() {
        Command selected = autoChooser.getSelected();
        Logger.info("Choosing autonomous command: {}", selected);
        if (selected == null) {
            Logger.error("ERROR: CANNOT FIND AUTONOMOUS COMMAND!");
            DriverStation.reportError("ERROR: CANNOT FIND AUTONOMOUS COMMAND!", false);
            return Commands.none();
        }
        return selected;
    }
}