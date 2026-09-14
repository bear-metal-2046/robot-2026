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

import org.tahomarobotics.robot.hopper.HopperSubsystem.HopperState;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static edu.wpi.first.units.Units.Seconds;

 // Disabled: spin hopper half a rotation after collecting for a while

public class Hopper implements HopperIF {
    private final HopperSubsystem hopper;
    private final Trigger indexingTrigger;
    private final Trigger ejectingTrigger;
    private final Trigger idleTrigger;

    public Hopper() {
        this(new HopperSubsystem());
    }

    Hopper(HopperSubsystem hopperSubsystem) {
        this.hopper = hopperSubsystem;

        indexingTrigger = new Trigger(() -> hopper.getCurrentState().equals(HopperState.INDEXING));
        ejectingTrigger = new Trigger(() -> hopper.getCurrentState().equals(HopperState.EJECTING));
        idleTrigger = new Trigger(() -> hopper.getCurrentState().equals(HopperState.IDLE));
    }

    public Command indexForBackwardsShot() {
        return hopper.run(() -> hopper.setState(HopperState.INDEXING_FOR_BACKWARDS_SHOT)).finallyDo(this::idleBase)
            .withName("Hopper index for backwards shot");
    }

    public Command index() {
        return hopper.run(() -> hopper.setState(HopperState.INDEXING)).finallyDo(this::idleBase)
                .withName("Hopper index");
    }

    public Command collect() {
        return hopper.run(() -> hopper.setState(HopperState.COLLECTING)).finallyDo(this::idleBase)
                .withName("Hopper collect");
    }

    public Command halfRotation() {
        return hopper.run(() -> hopper.setState(HopperState.HALF_ROTATION))
                .withTimeout(HopperConstants.HOPPER_HALF_ROTATION_TIME.in(Seconds))
                .finallyDo(this::idleBase)
                .withName("Hopper half rotation to superstructure");
    }

    public Command eject() {
        return hopper.run(() -> hopper.setState(HopperState.EJECTING)).withName("Hopper State Ejecting").
                finallyDo(this::idleBase);
    }

    private void idleBase() {
        hopper.setState(HopperState.IDLE);
    }

    public Command idle() {
        return hopper.runOnce(this::idleBase).withName("Hopper State Idle");
    }

    public Trigger isIndexing() {
        return indexingTrigger;
    }

    public Trigger isEjecting() {
        return ejectingTrigger;
    }

    public Trigger isIdle() {
        return idleTrigger;
    }

    public void bindToIndexingForBackwardsShotTriggers(Trigger... indexTriggers) {
        Trigger combinedIndexTrigger = new Trigger(() -> false);
        for (Trigger t : indexTriggers) {
            combinedIndexTrigger = combinedIndexTrigger.or(t);
        }
        combinedIndexTrigger.whileTrue(indexForBackwardsShot());
    }

    public void bindToIndexingTriggers(Trigger... indexTriggers) {
        Trigger combinedIndexTrigger = new Trigger(() -> false);
        for (Trigger t : indexTriggers) {
            combinedIndexTrigger = combinedIndexTrigger.or(t);
        }
        combinedIndexTrigger.whileTrue(index());
    }

    public void bindToCollectingTriggers(Trigger... indexTriggers) {
        Trigger combinedIndexTrigger = new Trigger(() -> false);
        for (Trigger t : indexTriggers) {
            combinedIndexTrigger = combinedIndexTrigger.or(t);
        }
        combinedIndexTrigger.whileTrue(collect());
    }

    public void removeDefaultCommand() {
        hopper.removeDefaultCommand();
    }

    public HopperSimulation getSimulation() {
        return hopper.simulation;
    }

    public TalonFX getFrontHopperMotor() {
        return hopper.getFrontHopperMotor();
    }

    public TalonFX getBackHopperMotor() {
        return hopper.getBackHopperMotor();
    }
}