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
import org.ironmaple.simulation.gamepieces.GamePiece;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.chassis.ChassisSimulation;
import org.tahomarobotics.robot.collector.CollectorSimulation;
import org.tahomarobotics.robot.shooter.ShooterSimulation;
import org.tahomarobotics.robot.indexer.IndexerSimulation;
import org.tahomarobotics.robot.hopper.HopperSimulation;
import org.tahomarobotics.robot.vision.VisionSimulation;

import com.pathplanner.lib.util.FlippingUtil;

import static edu.wpi.first.units.Units.*;

import java.util.List;
import java.util.Optional;
import java.util.stream.Collectors;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class Simulation {

    private static final Time SIM_LOOP_PERIOD = Seconds.of(0.002);
    private static final String FUEL_TYPE = RebuiltFuelOnField.REBUILT_FUEL_INFO.type();
    private static final Pose2d BLUE_START_POSE = new Pose2d(3, 3, Rotation2d.fromDegrees(0));
    private static final Pose2d RED_START_POSE = FlippingUtil.flipFieldPose(BLUE_START_POSE);

    private final SimulatedArena arena;
    
    // Simulations for subsystems
    private final ChassisSimulation chassisSimulation;
    private final VisionSimulation visionSimulation;
    private final CollectorSimulation collectorSimulation;
    private final ShooterSimulation shooterSimulation;
    private final IndexerSimulation indexerSimulation;
    private final HopperSimulation hopperSimulation;
    
    // Simulations for game pieces and interactions
    private final FuelIntakeSimulation fuelIntakeSimulation;
    private final ShooterGamePieceSimulation shooterGamePieceSimulation;
    private final HopperGamePieceSimulation hopperGamePieceSimulation;
    private final FuelSimulation fullFuelSimulation;

    // Alliance change detection
    private Optional<Alliance> lastAlliance = Optional.empty();
    private final Trigger allianceChangedTrigger = new Trigger(() -> {
        Optional<Alliance> current = DriverStation.getAlliance();
        boolean changed = current.isPresent() && !current.equals(lastAlliance);
        lastAlliance = current;
        return changed;
    });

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

        // create full fuel simulation and hook up to all relevant subsystems
        fullFuelSimulation = new FuelSimulation(
            collectorSimulation::getCollectorPivotPosition,
            collectorSimulation::getCollectorRollerVelocity,
            hopperSimulation::getHopperRollerVelocity,
            indexerSimulation::getIndexerRollerVelocity,
            shooterSimulation::getShooterRollerVelocity,
            shooterSimulation::getHoodAngle
        );

        // intake fuel from collector and feed into full fuel simulation
        // create fuel intake and hook up to collector simulation
        fuelIntakeSimulation = new FuelIntakeSimulation();
        fuelIntakeSimulation.setCollectorPivotPositionSupplier(collectorSimulation::getCollectorPivotPosition);
        fuelIntakeSimulation.setCollectorRollerVelocitySupplier(collectorSimulation::getCollectorRollerVelocity);
        fuelIntakeSimulation.setIntakePositionConsumer(fullFuelSimulation::intakeFuel);



        SimulatedArena.overrideSimulationTimings(SIM_LOOP_PERIOD, 1);

        // Set initial robot pose
        chassisSimulation.setPose(
            DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red ?
                RED_START_POSE :
                BLUE_START_POSE
        );

        // Reset robot pose when alliance changes
        allianceChangedTrigger.onTrue(
            Commands.runOnce(() -> 
                chassisSimulation.setPose(
                    DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red ? 
                        RED_START_POSE : 
                        BLUE_START_POSE
                )
            ).ignoringDisable(true)
        );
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
        collectorSimulation.simulationPeriodic(subFrame);
        shooterSimulation.simulationPeriodic(subFrame);
        indexerSimulation.simulationPeriodic(subFrame);
        hopperSimulation.simulationPeriodic(subFrame);
        
        fuelIntakeSimulation.simulationPeriodic(subFrame);
        fullFuelSimulation.simulationPeriodic(subFrame);
       
        publishFuelLocations();
    }

    private void publishFuelLocations() {
        List<Pose3d> fuels = SimulatedArena.getInstance().getGamePiecesByType(FUEL_TYPE).stream().map(GamePiece::getPose3d).collect(Collectors.toList());
        fuels.addAll(fullFuelSimulation.getFuelPoses());
        Logger.recordOutput("Sim/Fuels", fuels.toArray(Pose3d[]::new));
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