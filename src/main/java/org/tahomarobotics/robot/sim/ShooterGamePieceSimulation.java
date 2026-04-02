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
import java.util.Random;
import java.util.function.Consumer;
import java.util.function.Supplier;

import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;
import org.ironmaple.utils.FieldMirroringUtils;
import org.littletonrobotics.junction.AutoLogOutput;
import org.tahomarobotics.robot.shooter.ShooterConstants;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;

public class ShooterGamePieceSimulation extends AbstractSimulation {

    public enum ShooterPosition {
        LEFT(Inches.of(8)),
        RIGHT(Inches.of(-8));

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
    private final Consumer<Translation2d> placeFuel;
    
    private static final Time INDEXING_DELAY = Milliseconds.of(75);
    private static final Translation2d BASE_FUEL_PLACEMENT = new Translation2d(5.892, 4.0);
    private static final Random random = new Random();

    @AutoLogOutput(key="Sim/Score")
    private int score = 0;
    
    public ShooterGamePieceSimulation(
            HopperGamePieceSimulation hopperSimulation,
            Supplier<LinearVelocity> shooterVelocity,
            Supplier<LinearVelocity> feederVelocity,
            Supplier<Angle> shooterAngle,
            Consumer<Translation2d> placeFuel) {

        super(ShooterGamePieceSimulation.class.getSimpleName());
        this.shooterVelocity = shooterVelocity;
        this.feederVelocity = feederVelocity;
        this.shooterAngle = shooterAngle;
        this.hopperSimulation = hopperSimulation;
        this.placeFuel = placeFuel;

        this.shooterForwardOffset = Inches.of(-7.0);
        this.initialHeight = Inches.of(21.8);
    }

    @Override
    public void simulationPeriodic(int subFrame) {

       
        if (shooterVelocity.get().in(MetersPerSecond) <= 0 || feederVelocity.get().in(MetersPerSecond) <= 0.1) {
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
        Rotation2d shooterFacing = arena.getRobotPose().getRotation().plus(Rotation2d.k180deg);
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
                ShooterConstants.HOOD_ZERO_ANGLE.plus(Degrees.of(88)).minus(shooterAngle.get().unaryMinus()));
        arena.addGamePieceProjectile(fuel);
        fuel.setHitTargetCallBack(this::processScore);
    }

    private void processScore() {
        score++;
        Translation2d placement = BASE_FUEL_PLACEMENT.plus(new Translation2d(random.nextDouble(0.5, 3), random.nextDouble(-3, 3)));
        if (DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Red) {
            placement = FieldMirroringUtils.flip(placement);
        }
        placeFuel.accept(placement);
    }
}
