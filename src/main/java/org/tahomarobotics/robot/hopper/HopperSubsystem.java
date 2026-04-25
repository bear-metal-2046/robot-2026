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
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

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
import static org.tahomarobotics.robot.RobotMap.FRONT_HOPPER_MOTOR_ID;
import static org.tahomarobotics.robot.RobotMap.BACK_HOPPER_MOTOR_ID;

import java.util.function.Supplier;

public final class HopperSubsystem extends AbstractSubsystem {
    private final TalonFX frontHopperMotor = new TalonFX(FRONT_HOPPER_MOTOR_ID);
    private final TalonFX backHopperMotor = new TalonFX(BACK_HOPPER_MOTOR_ID);

    private final VoltageOut voltageOut = new VoltageOut(0.0);

    private final StatusSignal<Voltage> frontHopperVoltageSignal;
    private final StatusSignal<AngularVelocity> frontHopperVelocitySignal;
    private final StatusSignal<Current> frontHopperCurrentSignal;
    private final StatusSignal<Temperature> frontHopperTemperatureSignal;

    private final StatusSignal<Voltage> backHopperVoltageSignal;
    private final StatusSignal<AngularVelocity> backHopperVelocitySignal;
    private final StatusSignal<Current> backHopperCurrentSignal;
    private final StatusSignal<Temperature> backHopperTemperatureSignal;

    private HopperState currentState = HopperState.IDLE;

    final HopperSimulation simulation;

    HopperSubsystem() {
        RobustConfigurator.tryConfigureTalonFX("Front Hopper Motor", frontHopperMotor, HopperConstants.HOPPER_MOTOR_CONFIG);
        RobustConfigurator.tryConfigureTalonFX("Back Hopper Motor", backHopperMotor, HopperConstants.HOPPER_MOTOR_CONFIG);
        backHopperMotor.setControl(new Follower(frontHopperMotor.getDeviceID(), MotorAlignmentValue.Aligned)); // TODO if there are any issues, swap to seperate control requests

        frontHopperVoltageSignal = frontHopperMotor.getMotorVoltage();
        frontHopperVelocitySignal = frontHopperMotor.getVelocity();
        frontHopperCurrentSignal = frontHopperMotor.getSupplyCurrent();
        frontHopperTemperatureSignal = frontHopperMotor.getDeviceTemp();

        backHopperVoltageSignal = backHopperMotor.getMotorVoltage();
        backHopperVelocitySignal = backHopperMotor.getVelocity();
        backHopperCurrentSignal = backHopperMotor.getSupplyCurrent();
        backHopperTemperatureSignal = backHopperMotor.getDeviceTemp();

        BaseStatusSignal.setUpdateFrequencyForAll(50, frontHopperVoltageSignal, frontHopperVelocitySignal, frontHopperCurrentSignal, frontHopperTemperatureSignal, backHopperVoltageSignal, backHopperVelocitySignal, backHopperCurrentSignal, backHopperTemperatureSignal);

        frontHopperMotor.optimizeBusUtilization();
        backHopperMotor.optimizeBusUtilization();

        registerSysIdRoutine("Hopper Rollers", createHopperSysid());

        hopperRegisterSystemCheckRoutines("Hopper",
            () -> Commands.runOnce(() -> setState(HopperState.INDEXING), this).withName("Hopper Indexing System Check")
                .andThen(Commands.waitSeconds(5))
                .andThen(Commands.runOnce(() -> setState(HopperState.IDLE), this)).withName("Hopper System Check Finish"),
            new SystemCheckMotor("Front Hopper Motor",
            frontHopperMotor,
            HopperConstants.FRONT_HOPPER_MOTOR_NOMINAL_CURRENT_MAX,
            HopperConstants.FRONT_HOPPER_MOTOR_NOMINAL_CURRENT_MIN),
            new SystemCheckMotor("Hopper Motor",
            backHopperMotor,
            HopperConstants.BACK_HOPPER_MOTOR_NOMINAL_CURRENT_MAX,
            HopperConstants.BACK_HOPPER_MOTOR_NOMINAL_CURRENT_MIN));

        simulation = new HopperSimulation(frontHopperMotor.getSimState());
    }
    
    private void hopperRegisterSystemCheckRoutines(String name, Supplier<Command> command, SystemCheckMotor...motors) {
        registerSystemCheckRoutine(name, command, motors);
    }

    void setState(HopperState state) {
        currentState = state;
        frontHopperMotor.setControl(state.getControlRequest());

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
        return frontHopperVoltageSignal.getValue().plus(backHopperVoltageSignal.getValue());
    }

    public HopperState getCurrentState() {
        return currentState;
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(frontHopperVoltageSignal, frontHopperVelocitySignal, frontHopperCurrentSignal, frontHopperTemperatureSignal,
            backHopperCurrentSignal, backHopperVelocitySignal, backHopperVoltageSignal, backHopperTemperatureSignal);
        Logger.recordOutput("Hopper/Front Velocity", frontHopperVelocitySignal.getValue());
        Logger.recordOutput("Hopper/Front Voltage", frontHopperVoltageSignal.getValue());
        Logger.recordOutput("Hopper/Front Current", frontHopperCurrentSignal.getValue());
        Logger.recordOutput("Hopper/Front Motor Temperature", frontHopperTemperatureSignal.getValue().in(Fahrenheit));

        Logger.recordOutput("Hopper/Back Velocity", backHopperVelocitySignal.getValue());
        Logger.recordOutput("Hopper/Back Voltage", backHopperVoltageSignal.getValue());
        Logger.recordOutput("Hopper/Back Current", backHopperCurrentSignal.getValue());
        Logger.recordOutput("Hopper/Back Motor Temperature", backHopperTemperatureSignal.getValue().in(Fahrenheit));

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
                (volts) -> frontHopperMotor.setControl(voltageOut.withOutput(volts.in(Volts))),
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
        return frontHopperCurrentSignal.getValue().plus(backHopperCurrentSignal.getValue());
    }
}