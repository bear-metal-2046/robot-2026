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

import java.util.function.Supplier;

import org.tahomarobotics.robot.climber.ClimberSubsystem.ClimberState;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;

public class Climber implements ClimberIF {
    private final ClimberSubsystem climber;

    public Climber() {
        this(new ClimberSubsystem());
    }

    Climber(ClimberSubsystem climber) {
        this.climber = climber;
    }

    public Command stow() {
        return climber.runOnce(() -> climber.setClimberState(ClimberState.STOWED)).withName("Climber Stow");
    }

    public Command deploy() {
        return climber.runOnce(() -> climber.setClimberState(ClimberState.DEPLOYED)).withName("Climber Deploy");
    }

    public Command climb() {
        return climber.runOnce(() -> climber.setClimberState(ClimberState.CLIMBED)).withName("Climber Climb");
    }

    public Command zeroClimberCommand() {
        return climber.getZeroingCommand();
    }

    public Trigger isStowed() {
        return new Trigger(() -> climber.getCurrentClimberState() == ClimberState.STOWED);
    }

    public Trigger isDeployed() {
        return new Trigger(() -> climber.getCurrentClimberState() == ClimberState.DEPLOYED);
    }

    public Trigger isClimbed() {
        return new Trigger(() -> climber.getCurrentClimberState() == ClimberState.CLIMBED);
    }

    @Override
    public Supplier<Distance> getClimberPositionSupplier() {
        return climber.getClimberPositionSupplier();
    }

    public ClimberSimulation getSimulation() {
        return climber.simulation;
    }
}
