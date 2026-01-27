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
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static org.tahomarobotics.robot.collector.CollectorSubsystem.RollerState.*;
import static org.tahomarobotics.robot.collector.CollectorConstants.*;

public class Collector implements CollectorIF {
    private final CollectorSubsystem collector;

    private final Trigger isCollecting;
    private final Trigger isEjecting;
    private final Trigger isIdle;

    public Collector() {
        this(new CollectorSubsystem());
    }

    public Collector(CollectorSubsystem collectorSubsystem) {
        this.collector = collectorSubsystem;

        isCollecting = new Trigger(() -> collector.getCurrentState().equals(COLLECTING));
        isEjecting = new Trigger(() -> collector.getCurrentState().equals(EJECTING));
        isIdle = new Trigger(() -> collector.getCurrentState().equals(IDLE));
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

    public void setDefaultCommand(Command defaultCommand) {
        collector.setDefaultCommand(defaultCommand);
    }

    public void removeDefaultCommand() {
        collector.removeDefaultCommand();
    }

    public Trigger getIsCollecting() {
        return isCollecting;
    }

    public Trigger getIsEjecting() {
        return isEjecting;
    }

    public Trigger getIsIdle() {
        return isIdle;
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
}