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

import edu.wpi.first.units.Measure;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.tahomarobotics.robot.indexer.IndexerConstants.*;

public class Indexer implements IndexerIF {
    private final IndexerSubsystem indexer;

    private final Trigger indexerOffTrigger;
    private boolean indexerOff = true;

    public Indexer() {
        this(new IndexerSubsystem());
    }

    public Indexer(IndexerSubsystem indexerSubsystem) {
        this.indexer = indexerSubsystem;

        indexerOffTrigger = new Trigger(()-> indexerOff);
    }

    public Command turnOn(){
        return indexer.runOnce(()->
        {
            indexer.setAngularVelocity(INDEX_SPEED);
            indexerOff = false;
        });
    }

    public Command turnOff(){
        return indexer.runOnce(()->
        {
            indexer.stopMotor();
            indexerOff = true;
        });
    }

    //Double supplier for Dynamic indexer speed control
    public Command setIndexerSpeed(DoubleSupplier speed) {
        return runAtVelocity(() -> RotationsPerSecond.of(speed.getAsDouble()));
        }

        //overloaded for static indexer speed control
    public Command setIndexerSpeed(double speed) {
        return runAtVelocity(()-> RotationsPerSecond.of(speed));
    }

    //runs the indexer at a supplied angular velocity
    public Command runAtVelocity(Supplier<AngularVelocity> angularVelocitySupplier) {
        return Commands.runEnd(() -> indexer.setAngularVelocity(
                angularVelocitySupplier.get()),
                indexer::stopMotor,
                indexer);
        };

    public Trigger isOff() {
        return indexerOffTrigger;
    }

    public void removeDefaultCommand() {
        indexer.removeDefaultCommand();
    }
}
