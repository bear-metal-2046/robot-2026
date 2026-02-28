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
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.RobotMap.COLLECTOR_ROLLER_MOTOR_ID;
import static org.tahomarobotics.robot.RobotMap.*;
import static org.tahomarobotics.robot.collector.CollectorConstants.*;
import static org.tahomarobotics.robot.collector.CollectorSubsystem.RollerState.COLLECTING;

import java.util.function.Supplier;

public final class CollectorSubsystem extends AbstractSubsystem {
    private final TalonFX rollerMotor;
    //pivot controlled and logged via rightPivotMotor;
    private final TalonFX rightPivotMotor;
    private final TalonFX leftPivotMotor;
    private final VoltageOut rollerVoltageOut;
    private final VoltageOut pivotVoltageOut;

    private boolean hasBeenZeroed = false;

    private RollerState currentRollerState = RollerState.IDLE;
    private PivotState currentPivotState = PivotState.STOWED;

    private final StatusSignal<Voltage> rollerVoltageSignal;
    private final StatusSignal<AngularVelocity> rollerVelocitySignal;
    private final StatusSignal<Current> rollerCurrentSignal;

    private final StatusSignal<Voltage> pivotVoltageSignal;
    private final StatusSignal<AngularVelocity> pivotVelocitySignal;
    private final StatusSignal<Current> pivotCurrentSignal;
    private final StatusSignal<Angle> pivotPositionSignal;


    enum RollerState {
        EJECTING(new MotionMagicVelocityVoltage(EJECTING_SPEED), EJECTING_SPEED),
        IDLE(new NeutralOut(), RotationsPerSecond.of(0)),
        COLLECTING(new MotionMagicVelocityVoltage(COLLECTING_SPEED), COLLECTING_SPEED);

        final ControlRequest controlRequest;
        final AngularVelocity angularVelocity;

        RollerState(ControlRequest controlRequest, AngularVelocity angularVelocity) {
            this.controlRequest = controlRequest;
            this.angularVelocity = angularVelocity;
        }

    }

    enum PivotState{
        DEPLOYED(new MotionMagicVoltage(DEPLOYED_POSITION), DEPLOYED_POSITION),
        STOWED(new MotionMagicVoltage(STOWED_POSITION), STOWED_POSITION),
        ZEROING(new VoltageOut(ZEROING_VOLTAGE), ZERO_POSITION),
        PUSHING(new VoltageOut(TUSH_PUSH_VOLTAGE), STOWED_POSITION);

        final ControlRequest controlRequest;
        final Angle angle;

        PivotState(ControlRequest controlRequest, Angle angle) {
            this.controlRequest = controlRequest;
            this.angle = angle;
        }
    }

    void setRollerState(RollerState rollerState) {
        currentRollerState = rollerState;
        ControlRequest controlRequest = rollerState.controlRequest;

        Logger.recordOutput("Collector/Roller/Requested Velocity", currentRollerState.angularVelocity.in(RotationsPerSecond));
        Logger.recordOutput("Collector/Roller/State", currentRollerState);

        rollerMotor.setControl(controlRequest);
    }

    void setPivotState(PivotState pivotState) {
        currentPivotState = pivotState;
        ControlRequest controlRequest = pivotState.controlRequest;

        Logger.recordOutput("Collector/Pivot/Requested Position", currentPivotState.angle.in(Degrees));
        Logger.recordOutput("Collector/Pivot/State", currentPivotState);
        
        rightPivotMotor.setControl(controlRequest);
        org.tinylog.Logger.info("Collector set to state: " + pivotState);
    }

    private final CollectorSimulation simulation;

    CollectorSubsystem() {
        rollerMotor = new TalonFX(COLLECTOR_ROLLER_MOTOR_ID);
        rightPivotMotor = new TalonFX(COLLECTOR_RIGHT_PIVOT_MOTOR_ID);
        leftPivotMotor = new TalonFX(COLLECTOR_LEFT_PIVOT_MOTOR_ID);

        rollerVoltageOut = new VoltageOut(0.0);
        pivotVoltageOut = new VoltageOut(0.0);

        RobustConfigurator.tryConfigureTalonFX("rollerMotor", rollerMotor, COLLECTOR_ROLLER_MOTOR_CONFIG);
        RobustConfigurator.tryConfigureTalonFX("rightPivotMotor", rightPivotMotor, COLLECTOR_PIVOT_MOTOR_CONFIG);

        leftPivotMotor.setControl(new Follower(rightPivotMotor.getDeviceID(), MotorAlignmentValue.Opposed));

        rollerVoltageSignal = rollerMotor.getMotorVoltage();
        rollerVelocitySignal = rollerMotor.getVelocity();
        rollerCurrentSignal = rollerMotor.getSupplyCurrent();

        pivotVoltageSignal = rightPivotMotor.getMotorVoltage();
        pivotVelocitySignal = rightPivotMotor.getVelocity();
        pivotCurrentSignal = rightPivotMotor.getSupplyCurrent();
        pivotPositionSignal = rightPivotMotor.getPosition();
        
        registerSysIdRoutine("Collector Rollers", createRollerSysIdRoutine());
        registerSysIdRoutine("Collector Pivot", createPivotSysIdRoutine());

        collectorRegisterSystemCheckRoutine("Collector System Check", () -> 
            Commands.run(() -> {
                setRollerState(COLLECTING);})
                .andThen(Commands.waitSeconds(10))
                .andThen(() -> setRollerState(RollerState.IDLE))
                .andThen(Commands.run(() -> setPivotState(PivotState.DEPLOYED)))
                .andThen(Commands.run(() -> setPivotState(PivotState.STOWED)))
                .andThen(Commands.run(() -> setPivotState(PivotState.DEPLOYED)))
                .andThen(Commands.run(() -> setPivotState(PivotState.STOWED)))
        );

        simulation = Robot.isReal() ? null : new CollectorSimulation(
                rollerMotor.getSimState(), rightPivotMotor.getSimState()
        );

        //creates and binds a zeroing command to run the first time the robot is enabled
        setupZeroing();
    }

    private void collectorRegisterSystemCheckRoutine (String routineName, Supplier<Command> command) {
        SystemCheckMotor rollerSystemCheckMotor = new SystemCheckMotor(
            "Collector Roller Motor", 
            rollerMotor,
            COLLECTOR_ROLLER_MIN_NOMINAL_CURRENT,
            COLLECTOR_ROLLER_MAX_NOMINAL_CURRENT);

        SystemCheckMotor pivotSystemCheckMotor = new SystemCheckMotor(
            "Collector Pivot Motor",
            leftPivotMotor,
            COLLECTOR_PIVOT_MIN_NOMINAL_CURRENT, 
            COLLECTOR_PIVOT_MAX_NOMINAL_CURRENT);

        registerSystemCheckRoutine(routineName, command, rollerSystemCheckMotor, pivotSystemCheckMotor);
    }

    RollerState getCurrentRollerState() {
        return currentRollerState;
    }

    PivotState getCurrentPivotState()  {
        return currentPivotState;
    }

    public AngularVelocity getPivotVelocity() {
        return pivotVelocitySignal.getValue();
    }

   private void zeroPivotMotor() {
       rightPivotMotor.setPosition(ZERO_POSITION);
       hasBeenZeroed = true;
   }

   private void setupZeroing() {
       Trigger isZeroed = new Trigger(() -> this.hasBeenZeroed);
        RobotModeTriggers.teleop()
            .and(isZeroed.negate())
            .onTrue(getZeroingCommand());
   }

public Command getZeroingCommand() {
    return this.runOnce(() -> org.tinylog.Logger.info("Zeroing collector pivot motor..."))
            .andThen(this.runOnce(() -> setPivotState(PivotState.ZEROING)))
            .andThen(Commands.waitSeconds(ZEROING_DELAY))
            .andThen(Commands.waitUntil(() ->
                    getPivotVelocity().isNear(RotationsPerSecond.of(0), PIVOT_ZERO_VELOCITY_THRESHOLD)))
            .andThen(this.runOnce(this::zeroPivotMotor))
            .andThen(this.runOnce(() -> setPivotState(PivotState.STOWED))
                    .andThen(runOnce(() -> org.tinylog.Logger.info("Zeroed collector pivot motor"))));
}

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(rollerVoltageSignal, rollerVelocitySignal, rollerCurrentSignal,
                pivotVoltageSignal, pivotVelocitySignal, pivotCurrentSignal, pivotPositionSignal);
        Logger.recordOutput("Collector/Roller/Velocity", rollerVelocitySignal.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Collector/Roller/Voltage", rollerVoltageSignal.getValue());
        Logger.recordOutput("Collector/Roller/Current", rollerCurrentSignal.getValue());

        Logger.recordOutput("Collector/Pivot/Velocity", pivotVelocitySignal.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Collector/Pivot/Voltage", pivotVoltageSignal.getValue());
        Logger.recordOutput("Collector/Pivot/Current", pivotCurrentSignal.getValue());
        Logger.recordOutput("Collector/Pivot/Position", pivotPositionSignal.getValue().in(Degrees));

        Logger.recordOutput("Collector/Pivot/Left Velocity", leftPivotMotor.getVelocity().getValue().in(RotationsPerSecond));
        Logger.recordOutput("Collector/Pivot/Left Voltage", leftPivotMotor.getMotorVoltage().getValue());
        Logger.recordOutput("Collector/Pivot/Left Current", leftPivotMotor.getSupplyCurrent().getValue());
        Logger.recordOutput("Collector/Pivot/Left Position", leftPivotMotor.getPosition().getValue().in(Degrees));
    }

    public CollectorSimulation getSimulation() {
        return simulation;
    }

    private SysIdRoutine createRollerSysIdRoutine() {
        return new SysIdRoutine(
                new SysIdRoutine.Config(
                        Volts.of(1).per(Second),
                        Volts.of(4),
                        null,
                        state -> SignalLogger.writeString("State", state.toString())
                ),
                new SysIdRoutine.Mechanism(
                        (volts) -> rollerMotor.setControl(rollerVoltageOut.withOutput(volts.in(Volts))),
                        null,
                        this)
        );
    }

    private SysIdRoutine createPivotSysIdRoutine() {
        return new SysIdRoutine(new SysIdRoutine.Config(
                Volts.of(0.25).per(Second),
                Volts.of(1.5),
                null,
                state -> SignalLogger.writeString("State", state.toString())
        ),
                new SysIdRoutine.Mechanism(
                        (volts) -> rightPivotMotor.setControl(pivotVoltageOut.withOutput(volts.in(Volts))),
                        null,
                        this)
        );
    }

    public Supplier<Angle> getPivotAngleSupplier() {
        return () -> pivotPositionSignal.getValue();
    }

    @Override
    public Current getTotalCurrent() {
        return rollerCurrentSignal.getValue().plus(pivotCurrentSignal.getValue().plus(leftPivotMotor.getSupplyCurrent().getValue()));
    }
}