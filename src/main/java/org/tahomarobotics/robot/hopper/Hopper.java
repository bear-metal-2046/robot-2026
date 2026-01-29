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

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.tahomarobotics.robot.hopper.HopperConstants.HOPPER_ANGULAR_VELOCITY_DASHBOARD_KEY;
import static org.tahomarobotics.robot.hopper.HopperConstants.SET_ANGULAR_VELOCITY_DEFAULT;

public class Hopper implements HopperIF{
    private final HopperSubsystem hopper;

    private final Trigger isOffTrigger;
    private boolean isOff = true;

    public Hopper() {
        this(new HopperSubsystem());
    }

    Hopper(HopperSubsystem hopperSubsystem) {
        this.hopper = hopperSubsystem;

        isOffTrigger = new Trigger(() -> isOff);
    }

    public Command turnOn(){
        return hopper.runOnce(()->{hopper.setAngularVelocity(
                RotationsPerSecond.of(SmartDashboard.getNumber(
                        HOPPER_ANGULAR_VELOCITY_DASHBOARD_KEY,SET_ANGULAR_VELOCITY_DEFAULT.in(RotationsPerSecond))));
                isOff = false;
        });
    }

    public Command turnOff(){
        return hopper.runOnce(() -> {
                hopper.stopMotor();
                isOff = true;
        });
    }

    public Trigger isOff() {
        return isOffTrigger;
    }

    public void removeDefaultCommand() {
        hopper.removeDefaultCommand();
    }

    public HopperSimulation getSimulation() {
        return hopper.simulation;
    }

}