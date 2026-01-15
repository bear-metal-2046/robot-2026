package org.tahomarobotics.robot.vision;

import java.util.function.BiConsumer;
import java.util.function.Supplier;

import org.tahomarobotics.robot.util.TriConsumer;

import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Angle;

public class Vision {
    final VisionSubsystem vision;

    public Vision(TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer, Supplier<Angle> rollSupplier, Supplier<Angle> pitchSupplier) {
        this(new VisionSubsystem(visionMeasurementConsumer, rollSupplier, pitchSupplier));
    }

    private Vision(VisionSubsystem vision) {
        this.vision = vision;
    }
}
