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
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.chassis.ChassisSimulation;
import org.tahomarobotics.robot.climber.ClimberSimulation;
import org.tahomarobotics.robot.collector.CollectorSimulation;
import org.tahomarobotics.robot.shooter.ShooterSimulation;
import org.tahomarobotics.robot.util.PerformanceMonitor;
import org.tahomarobotics.robot.indexer.IndexerSimulation;
import org.tahomarobotics.robot.hopper.HopperSimulation;
import org.tahomarobotics.robot.vision.VisionSimulation;

import com.pathplanner.lib.util.FlippingUtil;

import static edu.wpi.first.units.Units.*;

import java.util.Optional;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class Simulation {

    private static final Time SIM_LOOP_PERIOD = Seconds.of(0.002);
    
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
    private final ClimberSimulation climberSimulation;

    // Simulations for game pieces and interactions
    private final GamePieceSimulation gamePieceSimulation;
    private final FuelIntakeSimulation fuelIntakeSimulation;
    private final ShooterGamePieceSimulation shooterGamePieceSimulation;
    private final HopperGamePieceSimulation hopperGamePieceSimulation;

    private final RobotBumpSim robotBumpSim;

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
            HopperSimulation hopperSimulation,
        ClimberSimulation climberSimulation) {

        this.arena = arena;
        this.chassisSimulation = chassisSimulation;
        this.visionSimulation = visionSimulation;
        this.collectorSimulation = collectorSimulation;
        this.shooterSimulation = shooterSimulation;
        this.indexerSimulation = indexerSimulation;
        this.hopperSimulation = hopperSimulation;
        this.climberSimulation = climberSimulation; 
        this.hopperGamePieceSimulation = new HopperGamePieceSimulation(
            collectorSimulation::getCollectorAngle);
            
        this.shooterGamePieceSimulation = new ShooterGamePieceSimulation(
            hopperGamePieceSimulation,
            shooterSimulation::getShooterVelocity,
            indexerSimulation::getIndexerVelocity,
            shooterSimulation::getShooterAngle);


        // create fuel intake and hook up to collector simulation
        this.fuelIntakeSimulation = new FuelIntakeSimulation(hopperGamePieceSimulation);
        collectorSimulation.setCollectorPositionConsumer(fuelIntakeSimulation.getIntakePositionConsumer());
        collectorSimulation.setCollectorVelocityConsumer(fuelIntakeSimulation.getIntakeVelocityConsumer());
        

        this.gamePieceSimulation = new GamePieceSimulation(() -> hopperGamePieceSimulation.getHopperFuel());

        PerformanceMonitor.registerTask("Simulation/Arena/", PerformanceMonitor.PERIOD_FAST_MS);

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

        // Set up realistic bump simulation
        robotBumpSim = new RobotBumpSim(chassisSimulation.getModuleOffsetsSupplier().get());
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

        // high rate
        PerformanceMonitor.logExecutionTime("Simulation/Arena/", () -> arena.simulationPeriodic());
        chassisSimulation.periodic(subFrame);

        // low rate
        visionSimulation.periodic(subFrame);
        collectorSimulation.periodic(subFrame);
        shooterSimulation.periodic(subFrame);
        indexerSimulation.periodic(subFrame);
        hopperSimulation.periodic(subFrame);
        if (climberSimulation != null) climberSimulation.periodic(subFrame);
        
        fuelIntakeSimulation.periodic(subFrame);
        hopperGamePieceSimulation.periodic(subFrame);
        shooterGamePieceSimulation.periodic(subFrame);
        gamePieceSimulation.periodic(subFrame);

        Pose2d simPose = chassisSimulation.getSimulatedDriveTrainPose().get();
        ChassisSpeeds fieldRelativeSpeeds = chassisSimulation.getDriveTrainSimulatedChassisSpeedsFieldRelative().get();

        Pose3d simPose3d = robotBumpSim.update(simPose, fieldRelativeSpeeds, 10);
        Logger.recordOutput("Chassis/Robot Pose with Bump Sim", simPose3d);

        // When on the ramp, override MapleSim's pose so the robot physically slides back instead of the correction being purely visual
        if (robotBumpSim.isOnRamp()) {
            chassisSimulation.setSimulationWorldPose(robotBumpSim.getSimWorldPose(simPose));
        }
    }


    public void bindControls(CommandXboxController driverController) {
        driverController.back().onTrue(Commands.runOnce(() -> resetFieldForAuto()).ignoringDisable(true));
    }
}