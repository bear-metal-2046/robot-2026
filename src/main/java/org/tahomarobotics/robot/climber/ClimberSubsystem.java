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
package org.tahomarobotics.robot.climber;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

import edu.wpi.first.wpilibj2.command.button.Trigger;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.RobotMap;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.RobustConfigurator;

import static edu.wpi.first.units.Units.*;
import static org.tahomarobotics.robot.climber.ClimberConstants.*;

import java.util.function.Supplier;

public class ClimberSubsystem extends AbstractSubsystem {
    // -- Motors --
    private final TalonFX climberMotor = new TalonFX(RobotMap.CLIMBER_MOTOR_ID);

    // -- Status signals --
    private final StatusSignal<Angle> climberPosition;
    private final StatusSignal<AngularVelocity> climberVelocity;
    private final StatusSignal<Voltage> climberVoltage;
    private final StatusSignal<Current> climberCurrent;

    // -- States --
    private ClimberState currentClimberState = ClimberState.STOWED;

    private boolean isZeroed = false;

    final ClimberSimulation simulation;
    
    ClimberSubsystem() {
        // Configure climber motor
        RobustConfigurator.tryConfigureTalonFX("Climber Motor", climberMotor, CLIMBER_MOTOR_CONFIG);

        // Bind status signals
        climberPosition = climberMotor.getPosition();
        climberVelocity = climberMotor.getVelocity();
        climberVoltage = climberMotor.getMotorVoltage();
        climberCurrent = climberMotor.getSupplyCurrent();

        // Initialize simulation
        simulation = new ClimberSimulation(climberMotor.getSimState());

        // Create and bind a zeroing command to run the first time the robot is enabled in teleop
        setupZeroing();
    }

    @Override
    public void subsystemPeriodic() {
        BaseStatusSignal.refreshAll(climberPosition, climberVelocity, climberVoltage, climberCurrent);

        Logger.recordOutput("Climber/Position", climberPosition.getValue().in(Rotations));
        Logger.recordOutput("Climber/Velocity", climberVelocity.getValue().in(RotationsPerSecond));
        Logger.recordOutput("Climber/Voltage", climberVoltage.getValue());
        Logger.recordOutput("Climber/Current", climberCurrent.getValue());
        Logger.recordOutput("Climber/Requested Position", currentClimberState.angle.in(Rotations));
        Logger.recordOutput("Climber/State", currentClimberState);

        
        climberMotor.getAppliedControl().getControlInfo().entrySet().forEach(entry -> Logger.recordOutput("Climber/ControlInfo/" + entry.getKey(), entry.getValue()));
    }

    // -- Zeroing --

    private void setupZeroing() {
        Trigger isZeroed = new Trigger(()-> this.isZeroed);
        RobotModeTriggers.teleop()
            .and(isZeroed.negate())
            .onTrue(getZeroingCommand());
    }

    public Command getZeroingCommand() {
        CurrentLimitsConfigs currentLimitsConfigs = new CurrentLimitsConfigs();

        return this.runOnce(() -> org.tinylog.Logger.info("Zeroing climber motor ..."))
            .andThen(() ->
                climberMotor.getConfigurator().apply(currentLimitsConfigs
                    .withStatorCurrentLimit(CLIMBER_ZEROING_CURRENT_LIMIT)))
            .andThen(this.runOnce(() -> setClimberState(ClimberState.ZEROING)))
            .andThen(Commands.waitSeconds(CLIMBER_ZEROING_DELAY))
            .andThen(Commands.waitUntil(() ->
                getClimberVelocity().isNear(RotationsPerSecond.of(0), CLIMBER_ZERO_VELOCITY_THRESHOLD))
            .andThen(this.runOnce(this::zeroClimberMotor))
            .andThen(() ->
                climberMotor.getConfigurator().apply(currentLimitsConfigs
                    .withStatorCurrentLimit(CLIMBER_CURRENT_LIMIT)))
            .andThen(this.runOnce(() -> setClimberState(ClimberState.STOWED)))
                    .andThen(runOnce(() -> org.tinylog.Logger.info("Zeroed climber motor")))).withName("Zero Climber");
    }

    private void zeroClimberMotor() {
        climberMotor.setPosition(CLIMBER_ZEROING_ANGLE);
        isZeroed = true;
    }

    // -- Setters --

    void setClimberState(ClimberState climberState) {
        currentClimberState = climberState;

        climberMotor.setControl(climberState.controlRequest);
    }

    // -- Getters --

    public ClimberState getCurrentClimberState() {
        return currentClimberState;
    }

    public Supplier<Distance> getClimberPositionSupplier() {
        return () -> Meters.of(climberPosition.getValue().in(Radians) * SPOOL_RADIUS.in(Meters));
    }

    private AngularVelocity getClimberVelocity() {
        return climberVelocity.getValue();
    }

    // -- States --
    enum ClimberState {
        ZEROING(new DutyCycleOut(CLIMBER_ZEROING_OUTPUT), CLIMBER_ZEROING_ANGLE),
        STOWED(new MotionMagicVoltage(CLIMBER_STOWED_ANGLE), CLIMBER_STOWED_ANGLE),
        DEPLOYED(new MotionMagicVoltage(CLIMBER_DEPLOYED_ANGLE), CLIMBER_DEPLOYED_ANGLE),
        CLIMBED(new MotionMagicVoltage(CLIMBER_CLIMBED_ANGLE), CLIMBER_CLIMBED_ANGLE);

        private final ControlRequest controlRequest;
        private final Angle angle;

        ClimberState(ControlRequest controlRequest, Angle angle) {
            this.controlRequest = controlRequest;
            this.angle = angle;
        }
    }

    @Override
    public Current getTotalCurrent() {
        return climberCurrent.getValue();
    }
}
