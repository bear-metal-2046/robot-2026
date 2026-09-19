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
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.Identity;
import org.tahomarobotics.robot.util.RobustConfigurator;

import java.util.function.Supplier;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.INDEXER_MOTOR_ID;
import static org.tahomarobotics.robot.RobotMap.INDEXER_REAR_MOTOR_ID;
import static org.tahomarobotics.robot.indexer.IndexerConstants.INDEXER_BACK_MOTOR_MAX_NOMINAL_CURRENT;
import static org.tahomarobotics.robot.indexer.IndexerConstants.INDEXER_BACK_MOTOR_MIN_NOMINAL_CURRENT;
import static org.tahomarobotics.robot.indexer.IndexerConstants.INDEXER_FRONT_MOTOR_MAX_NOMINAL_CURRENT;
import static org.tahomarobotics.robot.indexer.IndexerConstants.INDEXER_FRONT_MOTOR_MIN_NOMINAL_CURRENT;

public final class IndexerSubsystem extends AbstractSubsystem {
    private final TalonFX frontMotor = new TalonFX(INDEXER_MOTOR_ID);
    private final TalonFX backMotor = new TalonFX(INDEXER_REAR_MOTOR_ID);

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

        backVoltageSignal = backMotor.getMotorVoltage();
        backVelocitySignal = backMotor.getVelocity();
        backCurrentSignal = backMotor.getSupplyCurrent();

        // Note that this also increases the resolution of the CTRE Hoot logs for these status signals.
        // In this case, the resolution of the hoot log for these is significantly higher than the resolution 
        // of the wpilog made by AdvantageKit.
        BaseStatusSignal.setUpdateFrequencyForAll(
                50,
                voltageSignal,
                velocitySignal,
                currentSignal,
                frontMotor.getPosition(),

                backVoltageSignal,
                backVelocitySignal,
                backCurrentSignal,
                backMotor.getPosition());
        
        frontMotor.optimizeBusUtilization();
        backMotor.optimizeBusUtilization();

        registerSysIdRoutine("Indexer Motor", createIndexerSysid());

        indexerRegisterSystemCheckRoutine(this::indexerSystemCheckCommand);

        switch(Identity.getIdentity()) {
            case BEARODACTYL:
                RobustConfigurator.tryConfigureTalonFX("IndexerBackMotor",backMotor,IndexerConstants.INDEXER_REAR_MOTOR_CONFIG);
                break;
            case HINDENBEARG_MK2:
            default:
                RobustConfigurator.tryConfigureTalonFX("IndexerBackMotor",backMotor,IndexerConstants.INDEXER_MOTOR_CONFIG);
                backMotor.setControl(new Follower(frontMotor.getDeviceID(), MotorAlignmentValue.Opposed));
                break;
        }

        simulation = new IndexerSimulation(frontMotor.getSimState());

        setUpIndexerTuning();
    }

    public void setUpIndexerTuning() {
        TalonFXConfiguration configs = new TalonFXConfiguration();

        frontMotor.getConfigurator().refresh(configs);
        Slot0Configs slot0Configs = configs.Slot0;

        SmartDashboard.putNumber("Indexer kP", slot0Configs.kP);
        SmartDashboard.putNumber("Indexer kI", slot0Configs.kI);
        SmartDashboard.putNumber("Indexer kD", slot0Configs.kD);
        SmartDashboard.putNumber("Indexer kS", slot0Configs.kS);
        SmartDashboard.putNumber("Indexer kV", slot0Configs.kV);
        SmartDashboard.putNumber("Indexer kA", slot0Configs.kA);

        SmartDashboard.putData("Apply Indexer Gains", Commands.runOnce(() -> {
                double kP = SmartDashboard.getNumber("Indexer kP", 0);
                double kI = SmartDashboard.getNumber("Indexer kI", 0);
                double kD = SmartDashboard.getNumber("Indexer kD", 0);
                double kS = SmartDashboard.getNumber("Indexer kS", 0);
                double kV = SmartDashboard.getNumber("Indexer kV", 0);
                double kA = SmartDashboard.getNumber("Indexer kA", 0);

                frontMotor.getConfigurator().apply(new Slot0Configs()
                    .withKP(kP)
                    .withKI(kI)
                    .withKD(kD)
                    .withKS(kS)
                    .withKV(kV)
                    .withKA(kA));

                backMotor.getConfigurator().apply(new Slot0Configs()
                    .withKP(kP)
                    .withKI(kI)
                    .withKD(kD)
                    .withKS(kS)
                    .withKV(kV)
                    .withKA(kA));

                org.tinylog.Logger.info("Applied indexer gains");
        }).ignoringDisable(true));

        SmartDashboard.putData("Run Indexer", Commands.run(() -> {
            setState(IndexerState.INDEXING);
            Logger.recordOutput("Indexer/Target State", IndexerState.INDEXING.targetVelocity);
            org.tinylog.Logger.info("Running Indexer  ...");
        }).withTimeout(Seconds.of(1)).ignoringDisable(true));
    }

    void indexerRegisterSystemCheckRoutine(Supplier<Command> command) {
        this.registerSystemCheckRoutine("Indexer",
            command,
            new SystemCheckMotor(
                "Indexer Front Motor",
                frontMotor,
                INDEXER_FRONT_MOTOR_MIN_NOMINAL_CURRENT,
                INDEXER_FRONT_MOTOR_MAX_NOMINAL_CURRENT),
            new SystemCheckMotor("Indexer Back Motor",
                backMotor,
                INDEXER_BACK_MOTOR_MIN_NOMINAL_CURRENT,
                INDEXER_BACK_MOTOR_MAX_NOMINAL_CURRENT));
    }

    void setState(IndexerState state) {
        Logger.recordOutput("Indexer/State", state.toString());
        Logger.recordOutput("Indexer/Requested Velocity", state.targetVelocity);
        frontMotor.setControl(state.frontControlRequest);
        if (backMotor != null && Identity.getIdentity() == Identity.RobotIdentity.BEARODACTYL) {
            backMotor.setControl(state.frontControlRequest);
        }
    }

    private Command indexerSystemCheckCommand() {
        return Commands.run(() -> setState(IndexerState.INDEXING))
            .withTimeout(5)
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

    public boolean isMoving() {
        if (backMotor != null) {
            return !backVelocitySignal.getValue().isNear(RotationsPerSecond.of(0), IndexerConstants.EJECT_THRESHOLD);
        }

        return true;
    }

    @Override
    public Current getTotalCurrent() {
        return switch (Identity.getIdentity()) {
            case BEARODACTYL, SIMULATION, HINDENBEARG_MK2 -> currentSignal.getValue().plus(backCurrentSignal.getValue());
        };
    }

    enum IndexerState {
        IDLE(new VelocityVoltage(0), new NeutralOut(), RotationsPerSecond.of(0)),
        INDEXING(new VelocityVoltage(IndexerConstants.INDEX_SPEED), new VelocityVoltage(IndexerConstants.INDEX_SPEED), IndexerConstants.INDEX_SPEED),
        PASSING(new VelocityVoltage(IndexerConstants.PASS_SPEED), new VelocityVoltage(IndexerConstants.PASS_SPEED), IndexerConstants.PASS_SPEED),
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