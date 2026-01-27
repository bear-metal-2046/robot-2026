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
package org.tahomarobotics.robot.collector;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;
import org.tahomarobotics.robot.util.SysIDChooser;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.COLLECTOR_MOTOR_ID;
import static org.tahomarobotics.robot.collector.CollectorConstants.*;

public final class CollectorSubsystem extends AbstractSubsystem {
    private final TalonFX collectorMotor;
    private final VoltageOut voltageOut;
    private RollerState currentState = RollerState.IDLE;

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;

    enum RollerState {
        EJECTING(new MotionMagicVelocityVoltage(EJECTING_SPEED)),
        IDLE(new NeutralOut()),
        COLLECTING(new MotionMagicVelocityVoltage(COLLECTING_SPEED));

        final ControlRequest controlRequest;

        RollerState(ControlRequest controlRequest) {
            this.controlRequest = controlRequest;
        }

    }

    void setRollerState(RollerState rollerState) {
        currentState = rollerState;
        ControlRequest controlRequest = rollerState.controlRequest;

        if(controlRequest instanceof MotionMagicVelocityVoltage) {
            Logger.recordOutput("Collector/Requested Velocity", ((MotionMagicVelocityVoltage) controlRequest).getVelocityMeasure().in(RotationsPerSecond));
        }
        else if(controlRequest instanceof NeutralOut) {
            Logger.recordOutput("Collector/Requested Velocity", 0.0);
        }
        Logger.recordOutput("Collector/State", currentState);

        collectorMotor.setControl(controlRequest);
    }



    static SysIdRoutine sysIdRoutine;

    private final MotionMagicVelocityVoltage velocityRequest = new MotionMagicVelocityVoltage(0);
    private final CollectorSimulation simulation;

    CollectorSubsystem() {
        collectorMotor = new TalonFX(COLLECTOR_MOTOR_ID);
        voltageOut = new VoltageOut(0.0);

        RobustConfigurator.tryConfigureTalonFX("collectorMotor",collectorMotor,CollectorConstants.COLLECTOR_MOTOR_CONFIG);

        voltageSignal = collectorMotor.getMotorVoltage();
        velocitySignal = collectorMotor.getVelocity();
        currentSignal = collectorMotor.getSupplyCurrent();

        SysIDChooser.register("Collector Rollers", sysIdRoutine);

        sysIdRoutine = new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.of(1).per(Second),
                        Volts.of(4),
                        null,
                        state -> SignalLogger.writeString("State", state.toString())
                ),
                new SysIdRoutine.Mechanism(
                        (volts) -> collectorMotor.setControl(voltageOut.withOutput(volts.in(Volts))),
                        null,
                        this)

        );

        simulation = Robot.isReal() ? null : new CollectorSimulation(
            collectorMotor.getSimState()
        );
    }

    RollerState getCurrentState() {
        return currentState;
    }


    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal);
        Logger.recordOutput("Collector/Velocity", velocitySignal.getValue());
        Logger.recordOutput("Collector/Voltage", voltageSignal.getValue());
        Logger.recordOutput("Collector/Current", currentSignal.getValue());
    }

    public CollectorSimulation getSimulation() {
        return simulation;
    }

}