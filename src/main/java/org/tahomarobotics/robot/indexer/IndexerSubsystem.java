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
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

import java.util.function.Supplier;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.INDEXER_MOTOR_ID;
import static org.tahomarobotics.robot.indexer.IndexerConstants.NOMINAL_CURRENT;
import static org.tahomarobotics.robot.indexer.IndexerConstants.NOMINAL_CURRENT_TOLERANCE;

public final class IndexerSubsystem extends AbstractSubsystem {
    private final TalonFX indexerMotor = new TalonFX(INDEXER_MOTOR_ID);

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;

    private final VoltageOut voltOut = new VoltageOut(0d);
    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);

    final IndexerSimulation simulation;

    IndexerSubsystem() {
        // Configure motors
        RobustConfigurator.tryConfigureTalonFX("IndexerMotor",indexerMotor,IndexerConstants.INDEXER_MOTOR_CONFIG);

        // Assign status signals
        voltageSignal = indexerMotor.getMotorVoltage();
        velocitySignal = indexerMotor.getVelocity();
        currentSignal = indexerMotor.getSupplyCurrent();

        // Note that this also increases the resolution of the CTRE Hoot logs for these status signals.
        // In this case, the resolution of the hoot log for these is significantly higher than the resolution 
        // of the wpilog made by AdvantageKit.
        BaseStatusSignal.setUpdateFrequencyForAll(
                250,
                voltageSignal,
                velocitySignal,
                currentSignal,
                indexerMotor.getPosition());

        registerSysIdRoutine("Indexer Motor", createIndexerSysid());

        simulation = new IndexerSimulation(indexerMotor.getSimState());
    }

    void registerSystemCheckRoutine(Supplier<Command> command) {
        this.registerSystemCheckRoutine("indexerSystemCheck",command,indexerMotorCheck);
    };

    SystemCheckMotor indexerMotorCheck = new SystemCheckMotor("indexerMotorCheck",indexerMotor,
            NOMINAL_CURRENT.minus(NOMINAL_CURRENT_TOLERANCE),NOMINAL_CURRENT.plus(NOMINAL_CURRENT_TOLERANCE));

    void setAngularVelocity(AngularVelocity angularVelocity) {
        Logger.recordOutput("Indexer/Requested Velocity", angularVelocity.in(RotationsPerSecond));
        indexerMotor.setControl(velocityRequest.withVelocity(angularVelocity));
    }

    void stopMotor() {
        Logger.recordOutput("Indexer/Requested Velocity", RotationsPerSecond.of(0));
        indexerMotor.stopMotor();
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("Indexer/Velocity", velocitySignal.getValue());
        Logger.recordOutput("Indexer/Voltage", voltageSignal.getValue());
        Logger.recordOutput("Indexer/Current", currentSignal.getValue());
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
                (volts) -> indexerMotor.setControl(voltOut.withOutput(volts.in(Volts))),
                null,
                this
            )
        );
    }

    @Override
    public Current getTotalCurrent() {
        return currentSignal.getValue();
    }
}
