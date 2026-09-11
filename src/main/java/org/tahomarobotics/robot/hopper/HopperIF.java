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

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public interface HopperIF {
    default Command index() {
        return Commands.none();
    }
    
    default Command eject() {
        return Commands.none();
    }

    default Command idle() {
        return Commands.none();
    }

    default Command halfRotation() {
        return Commands.none();
    }

    default Trigger isIndexing() {
        return new Trigger(() -> false);
    }

    default Trigger isEjecting() {
        return new Trigger(() -> false);
    }

    default Trigger isIdle() {
        return new Trigger(() -> false);
    }

    default TalonFX getFrontHopperMotor() {
        return null;
    }

    default TalonFX getBackHopperMotor() {
        return null;
    }

    default void bindToIndexingForBackwardsShotTriggers(Trigger... indexTriggers) {}
    default void bindToIndexingTriggers(Trigger... indexTriggers) {}
    default void bindToCollectingTriggers(Trigger... indexTriggers) {}

    default void removeDefaultCommand() {}

    default HopperSimulation getSimulation() { return null; }
}