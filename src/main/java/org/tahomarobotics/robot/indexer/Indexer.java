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
import edu.wpi.first.wpilibj.motorcontrol.Talon;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import java.util.function.BooleanSupplier;

import org.tahomarobotics.robot.indexer.IndexerSubsystem.IndexerState;

import com.ctre.phoenix6.hardware.TalonFX;

public class Indexer implements IndexerIF {
    private final IndexerSubsystem indexer;

    private final Trigger isIndexingTrigger;
    private final Trigger isMovingTrigger;
    private boolean isIndexing = false;

    public Indexer() {
        this(new IndexerSubsystem());
    }

    public Indexer(IndexerSubsystem indexerSubsystem) {
        this.indexer = indexerSubsystem;
        isIndexingTrigger = new Trigger(()-> isIndexing);
        isMovingTrigger = new Trigger(indexer::isMoving);
    }

    public Command index(BooleanSupplier isPassing) {
        return indexer.run(() -> {
            if (isPassing.getAsBoolean()) {
                indexer.setState(IndexerState.PASSING);
            } else {
                indexer.setState(IndexerState.INDEXING);
            }
            isIndexing = true;
        }).finallyDo((this::turnOffBase));
    }

    public void turnOffBase() {
        indexer.setState(IndexerState.IDLE);
        isIndexing = false;
    }

    public Command turnOff(){
        return indexer.runOnce(this::turnOffBase).withName("Indexer Turn Off");
    }

    public Command eject() {
        return indexer.run(() -> indexer.setState(IndexerState.EJECTING))
            .finallyDo((this::turnOffBase)).withName("Eject Indexer");
    }

    public Trigger isIndexing() {
        return isIndexingTrigger;
    }

    public Trigger isMoving() {
        return isMovingTrigger;
    }

    public void removeDefaultCommand() {
        indexer.removeDefaultCommand();
    }

    public IndexerSimulation getSimulation() {
        return indexer.simulation;
    }

    public TalonFX getFrontIndexerMotor() {
        return indexer.getFrontMotor();
    }

    public TalonFX getBackIndexerMotor() {
        return indexer.getBackMotor();
    }
}
