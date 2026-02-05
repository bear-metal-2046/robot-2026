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

import static edu.wpi.first.units.Units.Meters;
import java.util.function.Supplier;

import static edu.wpi.first.units.Units.Degrees;
import org.littletonrobotics.junction.Logger;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class Shooter implements ShooterIF {
    private final ShooterSubsystem shooter;

    public Shooter() {
        this(new ShooterSubsystem());
    }

    public Shooter(ShooterSubsystem shooter) {
        this.shooter = shooter;
    }

    public Command turnOff() {
        return shooter.runOnce(() -> {
            shooter.stopShooterWheel();
        }).withName("Turn Off Shooter");
    }

    private void idleBase() {
        shooter.setAngularVelocity(ShooterConstants.IDLE_VELOCITY);
        shooter.setHoodAngle(ShooterConstants.MIN_HOOD_ANGLE);
    }

    public Command idle() {
        return shooter.runOnce(() -> {
            idleBase();
        }).withName("Idle Shooter");
    }

    public Command aimShooter(Supplier<Distance> distanceSupplier) {
        return shooter.run(() -> {
            Distance distance = distanceSupplier.get();

            Logger.recordOutput("Shooter/Aiming Distance", distance.in(Meters));

            Angle targetAngle = ShooterConstants.getAngleForDistance(distance);
            shooter.setHoodAngle(targetAngle);

            AngularVelocity targetVelocity = ShooterConstants.getVelocityForDistance(distance);
            shooter.setAngularVelocity(targetVelocity);
        }).finallyDo(this::idleBase)
        .withName("Aim Shooter");
    }

    public ShooterSimulation getSimulation() {
        return shooter.simulation;
    }

    @Override
    public Supplier<Angle> getHoodAngleSupplier() {
        return shooter.getHoodAngleSupplier();
    }

    public Command driveShooterAngle(DoubleSupplier rightTriggerAxis) {
        var cmd = shooter.run(() ->shooter.setHoodAngle(Degrees.of(-3.4 + 29.0 * rightTriggerAxis.getAsDouble())));
        shooter.setDefaultCommand(cmd);
        return cmd;

    }
}