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
package org.tahomarobotics.robot.sim;

import static edu.wpi.first.units.Units.*;

import java.util.function.Supplier;

import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;

public class ShooterSimulation extends AbstractSimulation {

    private final Arena2026Rebuilt arena = Arena2026Rebuilt.getInstance();
    private final Supplier<LinearVelocity> shooterVelocity;
    private final Supplier<LinearVelocity> feederVelocity;
    private final Supplier<Angle> shooterAngle;
    private final Translation2d shooterPositionOnRobot;
    private final Distance initialHeight;

    private static final LinearVelocity DEFAULT_SHOOTER_VELOCITY = MetersPerSecond.of(
        RevolutionsPerSecond.of(40).in(RadiansPerSecond) * Inches.of(2).in(Meters));

    private static final LinearVelocity DEFAULT_FEEDER_VELOCITY = MetersPerSecond.of(0);

    private static final Angle DEFAULT_SHOOTER_ANGLE = Degrees.of(65);

    public boolean hasFuel = false;

    public ShooterSimulation() {
        this(
            () -> DEFAULT_SHOOTER_VELOCITY,
            () -> DEFAULT_FEEDER_VELOCITY,
            () -> DEFAULT_SHOOTER_ANGLE
        );
    }

    public ShooterSimulation(
        Supplier<LinearVelocity> shooterVelocity, 
        Supplier<LinearVelocity> feederVelocity, 
        Supplier<Angle> shooterAngle) {

        super(ShooterSimulation.class.getSimpleName());
        this.shooterVelocity = shooterVelocity;
        this.feederVelocity = feederVelocity;
        this.shooterAngle = shooterAngle;

        this.shooterPositionOnRobot = new Translation2d(Inches.of(10), Inches.of(0));
        this.initialHeight = Inches.of(18);
    }

    @Override
    public void simulationPeriodic() {
     
        if (hasFuel) {

            hasFuel = false;
            
            Translation2d robotPosition = arena.getRobotPose().getTranslation();
            Rotation2d shooterFacing = arena.getRobotPose().getRotation();
            LinearVelocity launchingSpeed = shooterVelocity.get().div(2);

            RebuiltFuelOnFly fuel = new RebuiltFuelOnFly(
                robotPosition,
                shooterPositionOnRobot,
                new ChassisSpeeds(),
                shooterFacing,
                initialHeight,
                launchingSpeed,
                shooterAngle.get()) {
            };
            arena.addGamePieceProjectile(fuel);

        }
    }

    public void shoot() {
        hasFuel = true;
    }
    
}
