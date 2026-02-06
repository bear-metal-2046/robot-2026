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

import org.ironmaple.simulation.SimulatedArena;
import org.tahomarobotics.robot.chassis.ChassisSimulation;
import org.tahomarobotics.robot.collector.CollectorSimulation;
import org.tahomarobotics.robot.shooter.ShooterSimulation;
import org.tahomarobotics.robot.indexer.IndexerSimulation;
import org.tahomarobotics.robot.hopper.HopperSimulation;
import org.tahomarobotics.robot.vision.VisionSimulation;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class Simulation {
    private static final boolean ENABLE_GAMEPIECE_SIMULATION = true;

    private static final Time SIM_LOOP_PERIOD = Seconds.of(0.002);

    private final SimulatedArena arena;

    // Simulations for subsystems
    private final ChassisSimulation chassisSimulation;
    private final VisionSimulation visionSimulation;
    private final CollectorSimulation collectorSimulation;
    private final ShooterSimulation shooterSimulation;
    private final IndexerSimulation indexerSimulation;
    private final HopperSimulation hopperSimulation;

    // Simulations for game pieces and interactions
    private final GamePieceSimulation gamePieceSimulation;
    private final FuelIntakeSimulation fuelIntakeSimulation;
    private final ShooterGamePieceSimulation shooterGamePieceSimulation;
    private final HopperGamePieceSimulation hopperGamePieceSimulation;

    

    public Simulation(
            SimulatedArena arena,
            ChassisSimulation chassisSimulation,
            VisionSimulation visionSimulation,
            CollectorSimulation collectorSimulation, 
            ShooterSimulation shooterSimulation,
            IndexerSimulation indexerSimulation,
            HopperSimulation hopperSimulation) {

        this.arena = arena;
        this.chassisSimulation = chassisSimulation;
        this.visionSimulation = visionSimulation;
        this.collectorSimulation = collectorSimulation;
        this.shooterSimulation = shooterSimulation;
        this.indexerSimulation = indexerSimulation;
        this.hopperSimulation = hopperSimulation;

        this.hopperGamePieceSimulation = new HopperGamePieceSimulation();
        this.shooterGamePieceSimulation = new ShooterGamePieceSimulation(hopperGamePieceSimulation);


        // create fuel intake and hook up to collector simulation
        this.fuelIntakeSimulation = new FuelIntakeSimulation(hopperGamePieceSimulation);
        collectorSimulation.setCollectorPositionConsumer(fuelIntakeSimulation.getIntakePositionConsumer());
        collectorSimulation.setCollectorVelocityConsumer(fuelIntakeSimulation.getIntakeVelocityConsumer());
        

        this.gamePieceSimulation = new GamePieceSimulation(() -> hopperGamePieceSimulation.getHopperFuel());

        SimulatedArena.overrideSimulationTimings(SIM_LOOP_PERIOD, 1);

    }

    public void resetFieldForAuto() {
        arena.resetFieldForAuto();
        hopperGamePieceSimulation.initializeHopperForAuto();
    }

    /**
     * Called periodically during simulation mode at 500Hz divided into 10 sub-frames.
     * @param subFrame The current sub-frame (0-9)
     */
    public void simulationPeriodic(int subFrame) {

        arena.simulationPeriodic();
        chassisSimulation.simulationPeriodic(subFrame);
        visionSimulation.simulationPeriodic(subFrame);

        if (ENABLE_GAMEPIECE_SIMULATION) {
            collectorSimulation.simulationPeriodic(subFrame);
            shooterSimulation.simulationPeriodic(subFrame);
            indexerSimulation.simulationPeriodic(subFrame);
            hopperSimulation.simulationPeriodic(subFrame);
            
            fuelIntakeSimulation.simulationPeriodic(subFrame);
            hopperGamePieceSimulation.simulationPeriodic(subFrame);
            shooterGamePieceSimulation.simulationPeriodic(subFrame);
            gamePieceSimulation.simulationPeriodic(subFrame);
        }
    }

    private Command fireShooter() {
        return Commands.runEnd(
            () -> shooterGamePieceSimulation.shoot(true), 
            () -> shooterGamePieceSimulation.shoot(false));
    }

    public void bindControls(CommandXboxController driverController) {
        driverController.back().onTrue(Commands.runOnce(() -> resetFieldForAuto()));
        driverController.rightBumper().whileTrue(fireShooter());
    }
}