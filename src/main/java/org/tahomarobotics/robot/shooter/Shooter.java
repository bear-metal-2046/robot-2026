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
package org.tahomarobotics.robot.shooter;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import org.tinylog.Logger;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static org.tahomarobotics.robot.shooter.ShooterConstants.*;

public class Shooter implements ShooterIF {
    private final ShooterSubsystem shooter;

    private boolean shooterOff = true;
    private final Trigger shooterOffTrigger;

    public Shooter() {
        this(new ShooterSubsystem());
    }

    public Shooter(ShooterSubsystem shooter) {
        this.shooter = shooter;
        shooterOffTrigger = new Trigger(() -> shooterOff);

        Trigger isHoodZeroed = new Trigger(() -> shooter.isHoodZeroed());
        RobotModeTriggers.autonomous()
            .or(RobotModeTriggers.teleop())
            .and(isHoodZeroed.negate())
            .onTrue(zeroHoodCommand());
    }

    public Command turnOn(){
        return shooter.runOnce(()-> {
            shooterOff = false;
            shooter.setAngularVelocity(RotationsPerSecond.of(SmartDashboard.getNumber(SHOOTER_RPS_DASHBOARD_KEY, 0)));
        });
    }

    public Command turnOff(){
        return shooter.runOnce(() -> {
            shooterOff = true;
            shooter.stopMotor();
        });
    }

    private Command zeroHoodCommand() {
        return shooter.runOnce(() -> Logger.info("Zeroing hood motor..."))
                .andThen(shooter.runOnce(() -> shooter.setVoltageHoodMotor(HOOD_ZERO_VOLTAGE)))
                .andThen(Commands.waitSeconds(ShooterConstants.HOOD_ZERO_WAIT_TIME_SEC)) // Wait for a moment to allow time for some movement to occur
                .andThen(Commands.waitUntil(() -> shooter.getHoodVelocity().isNear(RotationsPerSecond.of(0), ShooterConstants.HOOD_ZERO_VELOCITY_THRESHOLD)))
                .andThen(shooter.runOnce(shooter::zeroHoodMotor));
    }

    public Command setHoodAngle(Angle targetAngle) {
        return shooter.runOnce(() -> shooter.setHoodAngle(targetAngle));
    }

    public void setDefaultCommand (Command defaultCommand) {
        shooter.setDefaultCommand(defaultCommand);
    }

    public Trigger isOff() {
        return shooterOffTrigger;
    }

    public void removeDefaultCommand() {
        shooter.removeDefaultCommand();
    }

    public ShooterSimulation getSimulation() {
        return shooter.simulation;
    }
}