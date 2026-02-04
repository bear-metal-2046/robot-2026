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

import java.util.EnumMap;
import java.util.Map;
import java.util.function.Supplier;

import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.RobotController;

public class ShooterGamePieceSimulation extends AbstractSimulation {

    public enum ShooterPosition {
        LEFT(Inches.of(6)),
        CENTER(Inches.of(0)),
        RIGHT(Inches.of(-6));

        public final Distance lateralOffset;

        ShooterPosition(Distance lateralOffset) {
            this.lateralOffset = lateralOffset;
        }
    }

    private final Map<ShooterPosition, Time> lastShotTimes = new EnumMap<>(ShooterPosition.class);

    private final Arena2026Rebuilt arena = Arena2026Rebuilt.getInstance();
    private final HopperGamePieceSimulation hopperSimulation;
    private final Supplier<LinearVelocity> shooterVelocity;
    private final Supplier<Angle> shooterAngle;
    private final Distance shooterForwardOffset;
    private final Distance initialHeight;
    private final Supplier<LinearVelocity> feederVelocity;

    private static final LinearVelocity DEFAULT_SHOOTER_VELOCITY = MetersPerSecond.of(
            RevolutionsPerSecond.of(40).in(RadiansPerSecond) * Inches.of(2).in(Meters));

    private static final LinearVelocity DEFAULT_FEEDER_VELOCITY = DEFAULT_SHOOTER_VELOCITY.div(2d);

    private static final Angle DEFAULT_SHOOTER_ANGLE = Degrees.of(65);
    private static final Time INDEXING_DELAY = Milliseconds.of(75);

    private static LinearVelocity shooterVelocityValue = MetersPerSecond.of(0d);

    public ShooterGamePieceSimulation(HopperGamePieceSimulation hopperSimulation) {
        this(hopperSimulation,
                () -> shooterVelocityValue,
                () -> DEFAULT_FEEDER_VELOCITY,
                () -> DEFAULT_SHOOTER_ANGLE);
    }

    public ShooterGamePieceSimulation(
            HopperGamePieceSimulation hopperSimulation,
            Supplier<LinearVelocity> shooterVelocity,
            Supplier<LinearVelocity> feederVelocity,
            Supplier<Angle> shooterAngle) {

        super(ShooterGamePieceSimulation.class.getSimpleName());
        this.shooterVelocity = shooterVelocity;
        this.feederVelocity = feederVelocity;
        this.shooterAngle = shooterAngle;
        this.hopperSimulation = hopperSimulation;

        this.shooterForwardOffset = Inches.of(10);
        this.initialHeight = Inches.of(18);
    }

    @Override
    public void simulationPeriodic(int subFrame) {

        if (subFrame != 0) {
            return;
        }

        if (shooterVelocity.get().in(MetersPerSecond) <= 0 || feederVelocity.get().in(MetersPerSecond) <= 0) {
            return;
        }

        for (ShooterPosition position : ShooterPosition.values()) {
            Time current = Microseconds.of(RobotController.getFPGATime());
            Time lastShot = lastShotTimes.getOrDefault(position, Microseconds.of(0));
            Time deltaTime = current.minus(lastShot);

            // will not ask for fuel if the indexing delay has not passed
            if (deltaTime.gte(INDEXING_DELAY) && hopperSimulation.obtainFuel(position)) {
                lastShotTimes.put(position, current);
                shootFromPosition(position);
                break;
            }
        }
    }

    private void shootFromPosition(ShooterPosition position) {
        Translation2d robotPosition = arena.getRobotPose().getTranslation();
        Rotation2d shooterFacing = arena.getRobotPose().getRotation();
        LinearVelocity launchingSpeed = shooterVelocity.get().div(2);

        Translation2d shooterPositionOnRobot = new Translation2d(
                shooterForwardOffset,
                position.lateralOffset);

        RebuiltFuelOnFly fuel = new RebuiltFuelOnFly(
                robotPosition,
                shooterPositionOnRobot,
                new ChassisSpeeds(),
                shooterFacing,
                initialHeight,
                launchingSpeed,
                shooterAngle.get());
        arena.addGamePieceProjectile(fuel);
    }

    public void shoot(boolean enable) {
        if (enable) {
            shooterVelocityValue = DEFAULT_SHOOTER_VELOCITY;
        } else {
            shooterVelocityValue = MetersPerSecond.of(0d);
        }
    }

}
