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
package org.tahomarobotics.robot.indexer;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.Identity;
import org.tahomarobotics.robot.util.RobustConfigurator;

import java.util.function.Supplier;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.INDEXER_MOTOR_ID;
import static org.tahomarobotics.robot.indexer.IndexerConstants.INDEXER_BACK_MOTOR_MIN_NOMINAL_CURRENT;
import static org.tahomarobotics.robot.indexer.IndexerConstants.INDEXER_BACK_MOTOR_MAX_NOMINAL_CURRENT;
import static org.tahomarobotics.robot.indexer.IndexerConstants.INDEXER_FRONT_MOTOR_MAX_NOMINAL_CURRENT;
import static org.tahomarobotics.robot.indexer.IndexerConstants.INDEXER_FRONT_MOTOR_MIN_NOMINAL_CURRENT;

public final class IndexerSubsystem extends AbstractSubsystem {
    private final TalonFX frontMotor = new TalonFX(INDEXER_MOTOR_ID);
    private final TalonFX backMotor;

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;

    private final StatusSignal<Voltage> backVoltageSignal;
    private final StatusSignal<AngularVelocity> backVelocitySignal;
    private final StatusSignal<Current> backCurrentSignal;

    private final VoltageOut voltOut = new VoltageOut(0d);

    final IndexerSimulation simulation;

    IndexerSubsystem() {
        // Configure motors
        RobustConfigurator.tryConfigureTalonFX("IndexerMotor",frontMotor,IndexerConstants.INDEXER_MOTOR_CONFIG);

        // Assign status signals
        voltageSignal = frontMotor.getMotorVoltage();
        velocitySignal = frontMotor.getVelocity();
        currentSignal = frontMotor.getSupplyCurrent();

        // Note that this also increases the resolution of the CTRE Hoot logs for these status signals.
        // In this case, the resolution of the hoot log for these is significantly higher than the resolution 
        // of the wpilog made by AdvantageKit.
        BaseStatusSignal.setUpdateFrequencyForAll(
                50,
                voltageSignal,
                velocitySignal,
                currentSignal,
                frontMotor.getPosition());
        
        frontMotor.optimizeBusUtilization();

        registerSysIdRoutine("Indexer Motor", createIndexerSysid());

        indexerBackRegisterSystemCheckRoutine(this::indexerSystemCheckCommand);
        indexerFrontRegisterSystemCheckRoutine(this::indexerSystemCheckCommand);

        switch(Identity.getIdentity()) {
            case SIMULATION:
            case BEARODACTYL:
            default:
                backMotor = new TalonFX(RobotMap.INDEXER_REAR_MOTOR_ID);
                RobustConfigurator.tryConfigureTalonFX("IndexerBackMotor",backMotor,IndexerConstants.INDEXER_REAR_MOTOR_CONFIG);

                backVoltageSignal = backMotor.getMotorVoltage();
                backVelocitySignal = backMotor.getVelocity();
                backCurrentSignal = backMotor.getSupplyCurrent();

                BaseStatusSignal.setUpdateFrequencyForAll(
                    50,
                    backVoltageSignal,
                    backVelocitySignal,
                    backCurrentSignal,
                    backMotor.getPosition());

                backMotor.optimizeBusUtilization();

                registerSysIdRoutine("Back Indexer Motor", createBackIndexerSysid());
                break;
            
            case COMP_BOT_B: {          
                backMotor = null;
                backVoltageSignal = null;
                backVelocitySignal = null;
                backCurrentSignal = null;
                break;
            }
        }

        simulation = new IndexerSimulation(frontMotor.getSimState());
    }

    void indexerBackRegisterSystemCheckRoutine(Supplier<Command> command) {
        switch(Identity.getIdentity()) {
            case BEARODACTYL:
            default:
                this.registerSystemCheckRoutine("indexerSystemCheck",command,
                    new SystemCheckMotor(
                        "indexerBackMotorCheck", 
                        backMotor,
                        INDEXER_BACK_MOTOR_MIN_NOMINAL_CURRENT,
                        INDEXER_BACK_MOTOR_MAX_NOMINAL_CURRENT));
                break;
            case COMP_BOT_B: {       
                org.tinylog.Logger.error("Comp bot B doesnt have a back indexer motor bub");
                break;
            }
        }
    };

    void indexerFrontRegisterSystemCheckRoutine(Supplier<Command> command) {
        this.registerSystemCheckRoutine("indexerSystemCheck",command,
            new SystemCheckMotor(
                "indexerMotorCheck", 
                frontMotor,
                INDEXER_FRONT_MOTOR_MIN_NOMINAL_CURRENT,
                INDEXER_FRONT_MOTOR_MAX_NOMINAL_CURRENT));
        }


    void setState(IndexerState state) {
        Logger.recordOutput("Indexer/State", state.toString());
        Logger.recordOutput("Indexer/Requested Velocity", state.targetVelocity);
        frontMotor.setControl(state.frontControlRequest);
        if (backMotor != null) {
            backMotor.setControl(state.frontControlRequest);
        }
    }

    private Command indexerSystemCheckCommand() {
        return Commands.run(() -> setState(IndexerState.INDEXING))
            .withTimeout(7)
            .andThen(Commands.runOnce(() -> setState(IndexerState.IDLE)))
            .withName("indexer system check");
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("Indexer/Velocity", velocitySignal.getValue());
        Logger.recordOutput("Indexer/Voltage", voltageSignal.getValue());
        Logger.recordOutput("Indexer/Current", currentSignal.getValue());
        if (backMotor != null) {
            BaseStatusSignal.refreshAll(backVoltageSignal, backVelocitySignal, backCurrentSignal);
            Logger.recordOutput("Indexer/Back Motor Velocity", backVelocitySignal.getValue());
            Logger.recordOutput("Indexer/Back Motor Voltage", backVoltageSignal.getValue());
            Logger.recordOutput("Indexer/Back Motor Current", backCurrentSignal.getValue());
        }
    }

    private SysIdRoutine createIndexerSysid() {
        return new SysIdRoutine(
            new SysIdRoutine.Config(
                null,        // Use default ramp ratLogger.addDataReceiver(new NT4Publisher());e (1 V/s)
                Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
                null,        // Use default timeout (10 s)
                // Log state with Phoenix SignalLogger class
                (state) -> SignalLogger.writeString("state", state.toString())
            ),
            new SysIdRoutine.Mechanism(
                (volts) ->frontMotor.setControl(voltOut.withOutput(volts.in(Volts))),
                null,
                this
            )
        );
    }

    private SysIdRoutine createBackIndexerSysid() {
        return new SysIdRoutine(
            new SysIdRoutine.Config(
                null,        // Use default ramp ratLogger.addDataReceiver(new NT4Publisher());e (1 V/s)
                Volts.of(4), // Reduce dynamic step voltage to 4 to prevent brownout
                null,        // Use default timeout (10 s)
                // Log state with Phoenix SignalLogger class
                (state) -> SignalLogger.writeString("state", state.toString())
            ),
            new SysIdRoutine.Mechanism(
                (volts) ->backMotor.setControl(voltOut.withOutput(volts.in(Volts))),
                null,
                this
            )
        );
    }

    public boolean isMoving() {
        if (backMotor != null) {
            return !backVelocitySignal.getValue().isNear(RotationsPerSecond.of(0), IndexerConstants.EJECT_THRESHOLD);
        }

        return true;
    }

    @Override
    public Current getTotalCurrent() {
        return switch (Identity.getIdentity()) {
            case BEARODACTYL, SIMULATION -> currentSignal.getValue().plus(backCurrentSignal.getValue());
            case COMP_BOT_B -> currentSignal.getValue();
        };
    }

    enum IndexerState {
        IDLE(new NeutralOut(), new NeutralOut(), RotationsPerSecond.of(0)),
        INDEXING(new VelocityVoltage(IndexerConstants.INDEX_SPEED), new VelocityVoltage(IndexerConstants.INDEX_SPEED), IndexerConstants.INDEX_SPEED),
        EJECTING(new VelocityVoltage(IndexerConstants.EJECT_SPEED), new VelocityVoltage(IndexerConstants.EJECT_SPEED), IndexerConstants.EJECT_SPEED);

        public final ControlRequest frontControlRequest;
        public final ControlRequest backControlRequest;
        public final AngularVelocity targetVelocity;
        
        IndexerState(ControlRequest frontControlRequest, ControlRequest backControlRequest, AngularVelocity targetVelocity) {
            this.frontControlRequest = frontControlRequest;
            this.backControlRequest = backControlRequest;
            this.targetVelocity = targetVelocity;
        }
    }
}
