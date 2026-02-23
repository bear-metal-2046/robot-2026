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
package org.tahomarobotics.robot;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.Identity;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

public class RobotVisualization extends AbstractSubsystem{

    private static final Pose3d ZEROED_POSE = new Pose3d(0, 0, 0, new Rotation3d(0, 0, 0));
    private static final Pose3d VISABLE_BUMPER_POSE = new Pose3d(0, 0, 0, new Rotation3d(0, 0, 0));
    private static final Pose3d HIDDEN_BUMPER_POSE = new Pose3d(0, 0, -100, new Rotation3d(0, 0, 0));

    private static final double EXT_OFFSET = Math.cos(Degrees.of(125).in(Radians));
    private static final double EXT_RANGE = Inches.of(12.0).in(Meters)/(1 - EXT_OFFSET);

    private static final Translation3d COLLECTOR_POSITION = switch(Identity.getIdentity()) {
        case BETA_BOT -> new Translation3d(0.265, 0, 0.16);
        default -> new Translation3d(Units.inchesToMeters(11.969), 0, Units.inchesToMeters(7.25));
    };

    private static final Translation3d HOOD_POSITION = switch(Identity.getIdentity()) {
        case BETA_BOT -> new Translation3d(-0.19, 0, 0.465);
        default -> new Translation3d(Units.inchesToMeters(-10.429), 0, Units.inchesToMeters(18.364));
    };

    private final Supplier<Angle> pivotAngleSupplier;
    private final Supplier<Angle> hoodAngleSupplier;
    private final Supplier<Distance> climberDistanceSupplier;

    public RobotVisualization(Supplier<Angle> pivotAngleSupplier, Supplier<Angle> hoodAngleSupplier, Supplier<Distance> climberDistanceSupplier) {
        this.pivotAngleSupplier = pivotAngleSupplier;
        this.hoodAngleSupplier = hoodAngleSupplier;
        this.climberDistanceSupplier = climberDistanceSupplier;
    }

    @Override
    public void subsystemPeriodic() {

        Logger.recordOutput("RobotVisualization/Zeroed/Robot", ZEROED_POSE);

        Pose3d blueBumper = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Blue ? VISABLE_BUMPER_POSE: HIDDEN_BUMPER_POSE;
        Pose3d redBumper = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red ? VISABLE_BUMPER_POSE: HIDDEN_BUMPER_POSE;

        double collectorAngle = pivotAngleSupplier.get().in(Radians);
        double hopperExtensionDistance = EXT_RANGE * (Math.cos(collectorAngle) - EXT_OFFSET);
        double hoodAngle = hoodAngleSupplier.get().plus(Degrees.of(-6.5)).in(Radians);

        Pose3d collector = new Pose3d(COLLECTOR_POSITION, new Rotation3d(0, -collectorAngle, 0));
        Pose3d hopperExtension = new Pose3d(hopperExtensionDistance, 0, 0, new Rotation3d(0, 0, 0));
        Pose3d shooterHood = new Pose3d(HOOD_POSITION, new Rotation3d(0, -hoodAngle, 0));
        Pose3d climber = new Pose3d(0.0,0,climberDistanceSupplier.get().in(Meters), new Rotation3d(0, 0, 0));

        Pose3d[] componentPoses = new Pose3d[] {
            blueBumper, 
            redBumper,
            collector,
            hopperExtension,
            shooterHood,
            climber
        };

        Logger.recordOutput("RobotVisualization/Zeroed/Comp", componentPoses);

    }
    
    @Override
    public Current getTotalCurrent() {
        return Amps.of(0);
    }
}
