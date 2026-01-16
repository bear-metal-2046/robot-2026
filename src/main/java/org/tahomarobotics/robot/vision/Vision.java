package org.tahomarobotics.robot.vision;

import java.util.function.BiConsumer;

import org.tahomarobotics.robot.util.TriConsumer;

import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class Vision {
    final VisionSubsystem vision;

    public Vision(TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer) {
        this(new VisionSubsystem(visionMeasurementConsumer));
    }

    private Vision(VisionSubsystem vision) {
        this.vision = vision;
    }

    public Command useIMUHeading() {
        return Commands.runOnce(vision::useIMUHeading);
    }

    public Command useVisionHeading() {
        return Commands.runOnce(vision::useVisionHeading);
    }

    public Command resetPitchAndRoll() {
        return Commands.runOnce(vision::resetPitchAndRoll);
    }
}
