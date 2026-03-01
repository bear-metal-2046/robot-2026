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
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import static edu.wpi.first.units.Units.*;

public class Shooter implements ShooterIF {
    private final ShooterSubsystem shooter;
    
    private boolean isUsingShotTable = true;

    public Shooter() {
        this(new ShooterSubsystem());
    }

    public Shooter(ShooterSubsystem shooter) {
        this.shooter = shooter;

        SmartDashboard.putData("Toggle Using Shot Table", Commands.runOnce(() -> isUsingShotTable = !isUsingShotTable));
    }

    public Command turnOff() {
        return shooter.runOnce(shooter::stopShooterWheel).withName("Turn Off Shooter");
    }

    /**
     * A command that will prepare the shooter to fire when the indexer and hopper feed balls into it
     * @return A command that will aim and spin the shooter until some outside code disables it
     */
    public Command aimShooter(Supplier<Distance> distanceSupplier) {
        return shooter.run(() -> {
                    Distance distance = distanceSupplier.get();
                    Angle targetHoodAngle = Degrees.of(SmartDashboard.getNumber("Shooter Angle", 0));
                    AngularVelocity targetVelocity = RotationsPerSecond.of(SmartDashboard.getNumber("Shooter Velocity", 0));

                    ShooterConstants.ShooterSolution solution =
                            ShooterConstants.getShooterSolution(distance);

                    if (isUsingShotTable) {
                        shooter.setHoodAngle(solution.hoodAngle());
                        shooter.setAngularVelocity(solution.velocity());
                    }
                    else {
                        shooter.setHoodAngle(targetHoodAngle);
                        shooter.setAngularVelocity(targetVelocity);
                    }

                    Logger.recordOutput("Shooter/AimingDistanceFeet", distance.in(Feet));
                    Logger.recordOutput("Shooter/TargetHoodAngle ", targetHoodAngle);
                    Logger.recordOutput("Shooter/TargetVelocityRPS", targetVelocity);
                    Logger.recordOutput("Shooter/Predicted Hood Angle", solution.hoodAngle().in(Degrees));
                    Logger.recordOutput("Shooter/Predicted Velocity", solution.velocity().in(RotationsPerSecond));

                }) .finallyDo(() -> {
                    shooter.stopShooterWheel();
                    shooter.setHoodAngle(ShooterConstants.MIN_HOOD_ANGLE);
                })
                .withName("Aim Shooter");
    }

    public Command zeroHoodCommand() {
        return shooter.getZeroingCommand();
    }

    public ShooterSimulation getSimulation() {
        return shooter.simulation;
    }

    @Override
    public Supplier<Angle> getHoodAngleSupplier() {
        return shooter.getHoodAngleSupplier();
    }
}