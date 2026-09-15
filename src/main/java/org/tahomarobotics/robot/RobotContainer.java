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

import org.tahomarobotics.robot.collector.Collector;
import org.tahomarobotics.robot.collector.CollectorIF;
import org.tahomarobotics.robot.hopper.Hopper;
import org.tahomarobotics.robot.hopper.HopperIF;

import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.auto.Autonomous;
import org.tahomarobotics.robot.indexer.Indexer;
import org.tahomarobotics.robot.indexer.IndexerIF;
import org.tahomarobotics.robot.shooter.Shooter;
import org.tahomarobotics.robot.shooter.ShooterIF;
import org.tahomarobotics.robot.vision.Vision;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.controls.VoltageOut;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import org.tahomarobotics.robot.chassis.Chassis;
import org.tahomarobotics.robot.climber.Climber;
import org.tahomarobotics.robot.climber.ClimberIF;
import org.tahomarobotics.robot.sim.Arena2026Rebuilt;
import org.tahomarobotics.robot.sim.Simulation;
import org.tahomarobotics.robot.util.Identity;

/**
 * The RobotContainer declares the robot's structure: subsystems, commands and simulations.
 * All the robot's components and their relationships are declared here rather than scattered
 * throughout the codebase.
 */
public final class RobotContainer implements AutoCloseable {

    // must be created first here this needs to override the instance provided
    // by since org.ironmaple.simulation.SimulatedArena.getInstance() is used
    // some of MapleSim
    private final Arena2026Rebuilt arena = Robot.isSimulation() ? Arena2026Rebuilt.getInstance() : null;

    public final Chassis chassis;
    public final Vision vision;
    public final HopperIF hopper;
    public final CollectorIF collector;
    public final IndexerIF indexer;
    public final ClimberIF climber;

    final OI oi;
    final RobotVisualization visualization;
    final Simulation simulation;
    final Autonomous auto;
    public ShooterIF shooter;

    VoltageOut voltageOut = new VoltageOut(0);

    public RobotContainer() {
        chassis = new Chassis();
        indexer = new Indexer();
        collector = new Collector();
        hopper = new Hopper();
        
        shooter = switch (Identity.getIdentity()) {
            case BEARODACTYL, SIMULATION, HINDENBEARG_MK2 -> new Shooter();
        };

        climber = switch (Identity.getIdentity()) {
            case SIMULATION -> new Climber();
            case BEARODACTYL, HINDENBEARG_MK2 -> new ClimberIF() {};
        };

        vision = new Vision(chassis::addVisionPositionMeasurement, chassis::getChassisHeading, chassis.isStopped());
        visualization = new RobotVisualization(
            collector.getPivotAngleSupplier(), 
            shooter.getHoodAngleSupplier(), 
            climber.getClimberPositionSupplier()
        );
        
        // Create simulation if needed
        simulation = Robot.isSimulation() ? new Simulation(
                arena,
                chassis.getSimulation(),
                vision.getSimulation(),
                collector.getSimulation(),
                shooter.getSimulation(),
                indexer.getSimulation(),
                hopper.getSimulation(),
                climber.getSimulation()
        ) : null;

        // Create operator interface
        oi = new OI(this);

        // Create autonomous
        auto = new Autonomous(this);

        hopper.bindToIndexingForBackwardsShotTriggers(indexer.isIndexing().and(shooter.isBackward()));
        hopper.bindToIndexingTriggers(indexer.isIndexing().and(shooter.isBackward().negate()));
        hopper.bindToCollectingTriggers(collector.isCollecting().and(indexer.isIndexing().negate()));
        // Disabled: spin hopper half a rotation after collecting for a while
        // collector.isHopperPushRequested().and(indexer.isIndexing().negate())
        // .onTrue(hopper.halfRotation().beforeStarting(collector.clearHopperPulseRequest()));

        SendableChooser<SysIdRoutine> sendableChooser = new SendableChooser<>();
        sendableChooser.addOption("Hopper Indexer", createHopperIndexerSysIdRoutine());
        SmartDashboard.putData("HopperIndexerSysIdRoutine", sendableChooser);
    }

    public SysIdRoutine createHopperIndexerSysIdRoutine() {
        return new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(1).per(Second),
                Volts.of(4),
                null,
                (state) -> SignalLogger.writeString("State", state.toString())
            ),
            
            new SysIdRoutine.Mechanism(
                (volts) -> {
                    double output = volts.in(Volts);
                    StatusCode frontHopperMotor = hopper.getFrontHopperMotor().setControl(voltageOut.withOutput(output));
                    StatusCode frontIndexerMotor = indexer.getFrontIndexerMotor().setControl(voltageOut.withOutput(output));

                    org.tinylog.Logger.info("HopperAndIndexer/FrontHopperMotorMotor" + hopper.getFrontHopperMotor().toString());
                    org.tinylog.Logger.info("HopperAndIndexer/BackHopperMotorMotor " + hopper.getBackHopperMotor().toString());

                    Logger.recordOutput("HopperAndIndexer/FrontHopperMotor", frontHopperMotor.toString());
                    Logger.recordOutput("HopperAndIndexer/FrontIndexerMotor", frontIndexerMotor.toString());
                },
                null,
                visualization
            ));
    }

    @Override
    public void close() {

    }

}