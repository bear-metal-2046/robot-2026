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

import java.util.function.Supplier;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public interface CollectorIF {

    default Command collect(){
        return Commands.none();
    }

    default Command eject(){
        return Commands.none();
    }


    default Command idle(){
        return Commands.none();
    }

    default Command deploy(){
        return Commands.none();
    }

    default Command stow(){
        return Commands.none();
    }

    default Command autoZeroCollectorCommand() {
        return Commands.none();
    }

    default Command tushPush() {
        return Commands.none();
    }

    default Command autoTushPush() {
        return Commands.none();
    }

    default Command autoTushShove() {
        return Commands.none();
    }

    default Trigger isCollecting() {return new Trigger(()-> false);}

    default Trigger isEjecting() {return new Trigger(()-> false);}

    default Trigger isIdle() {return new Trigger(()-> false);}

    default Trigger isDeployed() {return new Trigger(()-> false);}

    // Disabled: spin hopper half a rotation after collecting for a while
    // default Trigger isHopperPushRequested() {return new Trigger(()-> false);}
    //
    // default Command clearHopperPulseRequest() {
    //     return Commands.none();
    // }

    default void bindToShootingTriggers(Trigger... triggers) {}

    default CollectorSimulation getSimulation() {
        return null;
    }

    default Supplier<Angle> getPivotAngleSupplier() {
        return () -> Degrees.zero();
    }
}