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
package org.tahomarobotics.robot.hopper;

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
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;
import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.HOPPER_MOTOR_ID;

import java.util.function.Supplier;

public final class HopperSubsystem extends AbstractSubsystem {
    private final TalonFX hopperMotor = new TalonFX(HOPPER_MOTOR_ID);
    private final VoltageOut voltageOut = new VoltageOut(0.0);

    private final StatusSignal<Voltage> voltageSignal;
    private final StatusSignal<AngularVelocity> velocitySignal;
    private final StatusSignal<Current> currentSignal;
    private final StatusSignal<Temperature> temperatureSignal;

    private HopperState currentState = HopperState.IDLE;

    final HopperSimulation simulation;

    HopperSubsystem() {
        RobustConfigurator.tryConfigureTalonFX("Hopper Motor", hopperMotor, HopperConstants.HOPPER_MOTOR_CONFIG);

        voltageSignal = hopperMotor.getMotorVoltage();
        velocitySignal = hopperMotor.getVelocity();
        currentSignal = hopperMotor.getSupplyCurrent();
        temperatureSignal = hopperMotor.getDeviceTemp();

        BaseStatusSignal.setUpdateFrequencyForAll(50, voltageSignal, velocitySignal, currentSignal, temperatureSignal);

        hopperMotor.optimizeBusUtilization();

        registerSysIdRoutine("Hopper Rollers", createHopperSysid());

        hopperRegisterSystemCheckRoutines("Hopper",
            () -> Commands.runOnce(() -> setState(HopperState.INDEXING), this)
                .andThen(Commands.waitSeconds(5))
                .andThen(Commands.runOnce(() -> setState(HopperState.IDLE), this)),
            new SystemCheckMotor("Hopper Motor",
            hopperMotor,
            HopperConstants.HOPPER_MOTOR_NOMINAL_CURRENT_MIN,
            HopperConstants.HOPPER_MOTOR_NOMINAL_CURRENT_MAX));
        
        simulation = new HopperSimulation(hopperMotor.getSimState());
    }
    
    private void hopperRegisterSystemCheckRoutines(String name, Supplier<Command> command, SystemCheckMotor...motors) {
        registerSystemCheckRoutine(name, command, motors);
    }

    void setState(HopperState state) {
        currentState = state;
        hopperMotor.setControl(state.getControlRequest());

        // Log the requested velocity
        if (state.getControlRequest() instanceof MotionMagicVelocityVoltage) {
            Logger.recordOutput("Hopper/Requested Velocity",
                    ((MotionMagicVelocityVoltage) state.getControlRequest()).getVelocityMeasure().in(RotationsPerSecond));
        } else {
            // Assumes NeutralOut if the ControlRequest is not MotionMagicVelocityVoltage
            Logger.recordOutput("Hopper/Requested Velocity", 0.0);
        }
    }

    Voltage getAppliedVoltage() {
        return voltageSignal.getValue();
    }

    public HopperState getCurrentState() {
        return currentState;
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(voltageSignal, velocitySignal, currentSignal, temperatureSignal);
        Logger.recordOutput("Hopper/Velocity", velocitySignal.getValue());
        Logger.recordOutput("Hopper/Voltage", voltageSignal.getValue());
        Logger.recordOutput("Hopper/Current", currentSignal.getValue());
        Logger.recordOutput("Hopper/Motor Temperature", temperatureSignal.getValue().in(Fahrenheit));
        Logger.recordOutput("Hopper/State", currentState.name());
    }

    private SysIdRoutine createHopperSysid() {
        return new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(1).per(Second),
                Volts.of(4),
                null, 
                (state) -> SignalLogger.writeString("State", state.toString())
            ),
            new SysIdRoutine.Mechanism(
                (volts) -> hopperMotor.setControl(voltageOut.withOutput(volts.in(Volts))),
                null,
                this
            )
        );
    }

    enum HopperState {
        INDEXING(new MotionMagicVelocityVoltage(HopperConstants.INDEXING_VELOCITY)),
        INDEXING_FOR_BACKWARDS_SHOT(new MotionMagicVelocityVoltage(HopperConstants.BACKWARDS_SHOT_INDEXING_VELOCITY)),
        COLLECTING(new MotionMagicVelocityVoltage(HopperConstants.COLLECTING_VELOCITY)),
        EJECTING(new MotionMagicVelocityVoltage(HopperConstants.EJECTING_VELOCITY)),
        IDLE(new NeutralOut());

        HopperState(ControlRequest controlRequest) {
            this.controlRequest = controlRequest;
        }

        private final ControlRequest controlRequest;

        public ControlRequest getControlRequest() {
            return controlRequest;
        }
    }

    @Override
    public Current getTotalCurrent() {
        return currentSignal.getValue();
    }
}