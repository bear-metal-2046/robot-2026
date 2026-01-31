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

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.tahomarobotics.robot.collector.CollectorSubsystem.PivotState.*;
import static org.tahomarobotics.robot.collector.CollectorSubsystem.RollerState.*;

public class Collector implements CollectorIF {
    private final CollectorSubsystem collector;

    private final Trigger isCollecting;
    private final Trigger isEjecting;
    private final Trigger isIdle;
    private final Trigger isDeployed;
    private final Trigger isStowed;
    //renamed to isInZeroed to clarify that it doesn't mean that it has been zeroed in the past
    private final Trigger isInZeroed;
    private final Trigger isNotMoving;


    public Collector() {
        this(new CollectorSubsystem());
    }

    public Collector(CollectorSubsystem collectorSubsystem) {
        this.collector = collectorSubsystem;

        isCollecting = new Trigger(() -> collector.getCurrentRollerState().equals(COLLECTING));
        isEjecting = new Trigger(() -> collector.getCurrentRollerState().equals(EJECTING));
        isIdle = new Trigger(() -> collector.getCurrentRollerState().equals(IDLE));
        isDeployed = new Trigger(() -> collector.getCurrentPivotState().equals(DEPLOYED));
        isStowed = new Trigger(() -> collector.getCurrentPivotState().equals(STOWED));
        isInZeroed = new Trigger(() -> collector.getCurrentPivotState().equals(ZEROED));
        isNotMoving = new Trigger(()-> collector.getPivotVelocity().lt(RotationsPerSecond.of(0.01)))
                .debounce(0.1);

        //zero the collector when the robot is first enabled
        RobotModeTriggers.autonomous().or(RobotModeTriggers.teleop()).and(()->!collector.hasBeenZeroed)
                .onTrue(zero());
    }

    public Command collect() {
        return collector.runOnce(() -> collector.setRollerState(COLLECTING));
    }

    public Command eject() {
        return collector.runOnce(() -> collector.setRollerState(EJECTING));
    }

    public Command idle() {
        return collector.runOnce(() -> collector.setRollerState(IDLE));
    }

    public Command deploy() {
        return collector.runOnce(() -> collector.setPivotState(DEPLOYED));
    }

    public Command stow() {
        return collector.runOnce(() -> collector.setPivotState(STOWED));
    }

    public Command zero() {
        return collector.runOnce(() -> collector
                .setPivotMotorVoltage(CollectorConstants.ZEROING_VOLTAGE))
                .andThen(Commands.waitSeconds(0.1)) //gives the motor time to start moving
                .andThen(Commands.waitUntil(isNotMoving())
                .andThen(collector::zeroPivotMotor));
    }

    public Trigger isCollecting() {
        return isCollecting;
    }

    public Trigger isEjecting() {
        return isEjecting;
    }

    public Trigger isIdle() {
        return isIdle;
    }

    public Trigger isDeployed() {
        return isDeployed;
    }

    public Trigger isStowed() {
        return isStowed;
    }

    public Trigger isInZeroed() {
        return isInZeroed;
    }

    public Trigger isNotMoving() {
        return isNotMoving;
    }

    public CollectorSimulation getSimulation() {
        return collector.getSimulation();
    }
}