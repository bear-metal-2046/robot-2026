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

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static org.tahomarobotics.robot.collector.CollectorSubsystem.PivotState.*;
import static org.tahomarobotics.robot.collector.CollectorSubsystem.RollerState.*;

import java.util.function.Supplier;

import org.tahomarobotics.robot.collector.CollectorSubsystem.RollerState;

public class Collector implements CollectorIF {
    private final CollectorSubsystem collector;

    private final Trigger isCollecting;
    private final Trigger isEjecting;
    private final Trigger isIdle;
    private final Trigger isDeployed;


    public Collector() {
        this(new CollectorSubsystem());
    }

    public Collector(CollectorSubsystem collectorSubsystem) {
        this.collector = collectorSubsystem;

        isCollecting = new Trigger(() -> collector.getCurrentRollerState().equals(COLLECTING));
        isEjecting = new Trigger(() -> collector.getCurrentRollerState().equals(EJECTING));
        isIdle = new Trigger(() -> collector.getCurrentRollerState().equals(IDLE));
        isDeployed = new Trigger(() -> collector.getCurrentPivotState().equals(DEPLOYED));
    }

    public Command autoZeroCollectorCommand() {
        return collector.getAutoZeroingCommand();
    }

    /**
     * @return A command that will keep the collector deployed until some outside code disables it
     */
    public Command collect() {
        return collector.run(() -> collector.setRollerState(COLLECTING)).withName("Roller State Collecting").finallyDo(this::idleBase);
    }

    public Command eject() {
        return collector.run(() -> collector.setRollerState(EJECTING)).withName("Roller State Ejecting").finallyDo
                (this::idleBase);
    }

    private void idleBase() {
        collector.setRollerState(IDLE);
    }

    public Command idle() {
        return collector.runOnce(this::idleBase).withName("Roller State Idle");
    }

    public Command deploy() {
        return collector.runOnce(() -> collector.setPivotState(DEPLOYED)).withName("Pivot State Deployed");
    }

    public Command stow() {
        return collector.runOnce(() -> {
            collector.setPivotState(STOWED);
            collector.setRollerState(IDLE);
        }).withName("Pivot State Stowed");
    }

    public Command oldTushPush() {
        return collector.run(() -> collector.setPivotState(SECOND_PUSH))
            .alongWith(
                Commands.run(() -> collector.setRollerState(RollerState.TUSH_PUSH))
                .raceWith(Commands.waitSeconds(0.25))
                .until(() -> collector.getPivotAngle().gt(CollectorConstants.FIRST_TUSH_PUSH_POSITION))
                .finallyDo(() -> collector.setRollerState(IDLE)))
            .finallyDo(() -> collector.setRollerState(IDLE))
            .finallyDo(() -> collector.setPivotState(DEPLOYED))
            .withName("Tush Push");
    }

    public Command tushPush() {
        return collector.run(() -> collector.setPivotState(AUTO_TUSH_PUSH))
                .alongWith(
                    Commands.run(() -> collector.setRollerState(RollerState.COLLECTING))
                    .until(() -> collector.getPivotAngle().isNear(
                        CollectorConstants.SECOND_TUSH_PUSH_POSITION,
                        Degrees.of(2)))
                    .finallyDo(() -> collector.setRollerState(IDLE)))
                .finallyDo(() -> collector.setRollerState(IDLE))
                .finallyDo(() -> collector.setPivotState(DEPLOYED))
            .withName("Tush Push");
    }

    public Command autoTushPush() {
        return Commands.waitSeconds(1.3).andThen(
            collector.run(() -> collector.setPivotState(AUTO_TUSH_PUSH))
                .alongWith(
                    Commands.run(() -> collector.setRollerState(RollerState.COLLECTING))
                    .until(() -> collector.getPivotAngle().isNear(
                        CollectorConstants.SECOND_TUSH_PUSH_POSITION,
                        Degrees.of(2)))
                    .finallyDo(() -> collector.setRollerState(IDLE)))
                .finallyDo(() -> collector.setRollerState(IDLE))
                .finallyDo(() -> collector.setPivotState(DEPLOYED)))
            .withName("Tush Push");
    }

    public Command autoTushShove() {
        return Commands.waitSeconds(1.3).andThen(
            collector.run(() -> {
                collector.setPivotState(AUTO_TUSH_SHOVE_LOW);
                collector.setRollerState(COLLECTING);})
                .raceWith(Commands.waitSeconds(2))
                .andThen(() -> collector.setPivotState(AUTO_TUSH_SHOVE_HIGH))
                .until(() -> collector.getPivotAngle().isNear(
                    CollectorConstants.SECOND_TUSH_PUSH_POSITION,
                    Degrees.of(2)))
                .finallyDo(() -> {
                    collector.setPivotState(DEPLOYED);
                    collector.setRollerState(COLLECTING);
                })
            .withName("Auto Tush Shove"));
    }

    public void bindToShootingTriggers(Trigger... indexTriggers) {
        Trigger combinedShootingTrigger = new Trigger(() -> false);
        for (Trigger t : indexTriggers) {
            combinedShootingTrigger = combinedShootingTrigger.or(t);
        }
        combinedShootingTrigger.whileTrue(tushPush());
    }

    public Command disableFastCollect() {
        return Commands.runOnce(() -> collector.disableFasterCollector(true)).withName("Disable Fast Collect");
    }

    // Disabled: spin hopper half a rotation after collecting for a while
    // /**
    //  * @return A trigger that becomes true once the collector has been collecting for the threshold
    //  * amount of time, requesting the hopper spin half a rotation to push balls into the superstructure
    //  */
    // public Trigger isHopperPushRequested() {
    //     return new Trigger(collector::isHopperHalfRotationRequested);
    // }
    //
    // public Command clearHopperPulseRequest() {
    //     return Commands.runOnce(collector::clearHopperHalfRotationRequest).withName("Clear Hopper Pulse Request");
    // }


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

    public CollectorSimulation getSimulation() {
        return collector.getSimulation();
    }

    public Supplier<Angle> getPivotAngleSupplier() {
        return collector.getPivotAngleSupplier();
    }
}
