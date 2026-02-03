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
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;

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
    }

    public Command turnOff() {
        return shooter.runOnce(() -> {
            shooter.stopShooterWheel();
            shooterOff = true;
        });
    }

    public Command aimShooter(Supplier<Distance> distanceSupplier) {
        return shooter.run(() -> {
            Distance distance = distanceSupplier.get();

            Logger.recordOutput("Shooter/Aiming Distance", distance.in(Meters));

            Angle targetAngle = getAngleForDistance(distance);
            shooter.setHoodAngle(targetAngle);

            AngularVelocity targetVelocity = getVelocityForDistance(distance);
            shooter.setAngularVelocity(targetVelocity);

            shooterOff = false;
        });
    }

    public Angle getAngleForDistance(Distance distance) {
        return Degrees.of(30);
    }

    public AngularVelocity getVelocityForDistance(Distance distance) {
        return RotationsPerSecond.of(60);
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

    public ShooterSimulation getSimulation() {
        return shooter.simulation;
    }
}