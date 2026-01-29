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
package org.tahomarobotics.robot.sim;

import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.livewindow.LiveWindow;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.ironmaple.simulation.SimulatedArena;
import org.json.simple.parser.ParseException;
import org.tahomarobotics.robot.chassis.ChassisSimulation;
import org.tahomarobotics.robot.collector.CollectorSimulation;
import org.tahomarobotics.robot.vision.VisionSimulation;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import org.tinylog.Logger;

import java.io.IOException;

public class Simulation {

    private static final Time SIM_LOOP_PERIOD = Seconds.of(0.002);

    private final SimulatedArena arena;
    private final ChassisSimulation chassisSimulation;
    private final VisionSimulation visionSimulation;
    private final CollectorSimulation collectorSimulation;
    private final GamePieceSimulation gamePieceSimulation;
    private final CollectorIntakeSimulation collectorIntakeSimulation;
    private final ShooterSimulation shooterSimulation;
    private final HopperSimulation hopperSimulation;
    

    public Simulation(
            SimulatedArena arena,
            ChassisSimulation chassisSimulation,
            VisionSimulation visionSimulation,
            CollectorSimulation collectorSimulation) {

        this.arena = arena;
        this.chassisSimulation = chassisSimulation;
        this.visionSimulation = visionSimulation;
        this.collectorSimulation = collectorSimulation;
        
        this.hopperSimulation = new HopperSimulation();
        this.shooterSimulation = new ShooterSimulation(hopperSimulation);
        this.collectorIntakeSimulation = new CollectorIntakeSimulation(hopperSimulation);
        this.gamePieceSimulation = new GamePieceSimulation(() -> hopperSimulation.getHopperFuel());
        SmartDashboard.putData("[Sim] Go to Depot Auto Starting Position", Commands.runOnce(() -> {
            try {
                Pose2d startingPose = PathPlannerPath.fromPathFile("Depot Auto").getStartingHolonomicPose().get();
                chassisSimulation.setPose(startingPose);
                Logger.info("START X: " + startingPose.getX());
            } catch (IOException e) {
                throw new RuntimeException(e);
            } catch (ParseException e) {
                throw new RuntimeException(e);
            }
        }));
        LiveWindow.disableAllTelemetry();

        SimulatedArena.overrideSimulationTimings(SIM_LOOP_PERIOD, 1);

    }

    public void resetFieldForAuto() {
        arena.resetFieldForAuto();
        hopperSimulation.initializeHopperForAuto();
    }

    /**
     * Called periodically during simulation mode at 500Hz divided into 10 sub-frames.
     * @param subFrame The current sub-frame (0-9)
     */
    public void simulationPeriodic(int subFrame) {
        
        arena.simulationPeriodic();
        chassisSimulation.simulationPeriodic(subFrame);
        visionSimulation.simulationPeriodic(subFrame);
        collectorSimulation.simulationPeriodic(subFrame);
        
        collectorIntakeSimulation.simulationPeriodic(subFrame);
        hopperSimulation.simulationPeriodic(subFrame);
        shooterSimulation.simulationPeriodic(subFrame);
        gamePieceSimulation.simulationPeriodic(subFrame);
    }

    private Command fireShooter() {
        return Commands.runEnd(
            () -> shooterSimulation.shoot(true), 
            () -> shooterSimulation.shoot(false));
    }

    public void bindControls(CommandXboxController driverController) {
        driverController.back().onTrue(Commands.runOnce(() -> resetFieldForAuto()));
        driverController.rightBumper().whileTrue(fireShooter());
    }
}