package org.tahomarobotics.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

public class RobotVisualization {

    private static final Pose3d ZEROED_POSE = new Pose3d(0, 0, 0, new Rotation3d(0, 0, 0));
    private static final Pose3d VISABLE_BUMPER_POSE = new Pose3d(0, 0, 0, new Rotation3d(0, 0, 0));
    private static final Pose3d HIDDEN_BUMPER_POSE = new Pose3d(0, 0, -100, new Rotation3d(0, 0, 0));

    private static final double EXT_OFFSET = Math.cos(Degrees.of(125).in(Radians));
    private static final double EXT_RANGE = Inches.of(12.0).in(Meters)/(1 - EXT_OFFSET);

    private final Supplier<Angle> pivotAngleSupplier;
    private final Supplier<Angle> hoodAngleSupplier;

    public RobotVisualization(Supplier<Angle> pivotAngleSupplier, Supplier<Angle> hoodAngleSupplier) {
        this.pivotAngleSupplier = pivotAngleSupplier;
        this.hoodAngleSupplier = hoodAngleSupplier;
    }

    public void subsystemPeriodic() {

        Logger.recordOutput("RobotVisualization/Zeroed/Robot", ZEROED_POSE);

        Pose3d blueBumper = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Blue ? VISABLE_BUMPER_POSE: HIDDEN_BUMPER_POSE;
        Pose3d redBumper = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red ? VISABLE_BUMPER_POSE: HIDDEN_BUMPER_POSE;

        double collectorAngle = pivotAngleSupplier.get().in(Radians);
        double hopperExtensionDistance = EXT_RANGE * (Math.cos(collectorAngle) - EXT_OFFSET);
        double hoodAngle = hoodAngleSupplier.get().plus(Degrees.of(-6.5)).in(Radians);

        Pose3d collector = new Pose3d(0.265, 0, 0.16, new Rotation3d(0, -collectorAngle, 0));
        Pose3d hopperExtension = new Pose3d(hopperExtensionDistance, 0, 0, new Rotation3d(0, 0, 0));
        Pose3d shooterHood = new Pose3d(-0.19,0,0.465, new Rotation3d(0, -hoodAngle, 0));

        Pose3d[] componentPoses = new Pose3d[] {
            blueBumper, 
            redBumper,
            collector,
            hopperExtension,
            shooterHood
        };

        Logger.recordOutput("RobotVisualization/Zeroed/Comp", componentPoses);

    }
    
}
