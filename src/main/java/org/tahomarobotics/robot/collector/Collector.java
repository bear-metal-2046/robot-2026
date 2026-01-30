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

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static org.tahomarobotics.robot.collector.CollectorSubsystem.PivotState.*;
import static org.tahomarobotics.robot.collector.CollectorSubsystem.RollerState.*;
import static org.tahomarobotics.robot.collector.CollectorConstants.*;

public class Collector implements CollectorIF {
    private final CollectorSubsystem collector;

    private final Trigger isCollecting;
    private final Trigger isEjecting;
    private final Trigger isIdle;
    private final Trigger isDeployed;
    private final Trigger isStowed;
    private final Trigger isZeroed;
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
        isZeroed = new Trigger(() -> collector.getCurrentPivotState().equals(ZEROED));
        isNotMoving = new Trigger(()-> collector.getPivotVelocity().lt(RotationsPerSecond.of(0.01)))
                .debounce(0.1);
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

    public Command deploy() {return collector.runOnce(() -> collector.setPivotState(DEPLOYED));}

    public Command stow() {return collector.runOnce(() -> collector.setPivotState(STOWED));}

//    Current:
//    public Command zeroCollector() {
//        return collector.runOnce(() -> collector.setPivotMotorVoltage(CollectorConstants.ZEROING_VOLTAGE)).
//                andThen(Commands.waitSeconds(1.5))
//                .andThen(Commands.waitUntil(isNotMoving)
//                        .andThen(collector::zeroPivotMotor));
//    }

//    Attempt that won't build:
//    public Command zero() {
//        return new FunctionalCommand(
//                () -> {collector.setPivotMotorVoltage(ZEROING_VOLTAGE);
//                    Timer timer = new Timer();},
//                () -> {},
//                () -> {collector.zeroPivotMotor();},
//                (interupted) -> isNotMoving,
//                collector);
//    }
//    Example that did build:
//    public Command zero() {
//        //Timer timer = new Timer();  timer functionality removed to try and stop loop overrun problems
//        //timer.restart();
//        return new FunctionalCommand(
//                () -> {subsystem.setDeploymentVoltage(ZEROING_VOLTAGE);}, //onInit, starts motors moving slowly and tracks elapsed time from then
//                () -> { }, //onExecute, motors will be running automatically during this period
//                (interrupted) -> {subsystem.setDeployAngleValue(ZEROED.angle); //onEnd, resets angle reading
//                    subsystem.setTargetDeploymentState(ZEROED); //updates the targetDeploymentState
//                    subsystem.setDeploymentVoltage(Volts.zero()); }, //stops motors from possible residual movement
//
//                isDeployStopped(),//.or(()->timer.hasElapsed(5)), //isFinished, checks that the climber has hit the backstop
//                subsystem); //requirements
//    }
    public Trigger isCollecting() {
        return isCollecting;
    }

    public Trigger isEjecting() {
        return isEjecting;
    }

    public Trigger isIdle() {
        return isIdle;
    }

    public Trigger isDeployed() {return isDeployed;}

    public Trigger isStowed() {return isStowed;}

    public Trigger isZeroed() {return isZeroed;}

    public CollectorSimulation getSimulation() {
        return collector.getSimulation();
    }
}