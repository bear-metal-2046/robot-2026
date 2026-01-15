package org.tahomarobotics.robot.vision;

import java.util.Arrays;
import java.util.List;
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.TriConsumer;

import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Angle;

public class VisionSubsystem extends AbstractSubsystem {

    private final List<Limelight> limelights;
    private final TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer;
    Supplier<Angle> rollSupplier;
    Supplier<Angle> pitchSupplier;

    VisionSubsystem(TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer, Supplier<Angle> rollSupplier, Supplier<Angle> pitchSupplier){
        this(visionMeasurementConsumer, rollSupplier, pitchSupplier, new Limelight(VisionConstants.TEST_CAMERA, rollSupplier, pitchSupplier));
    }

    private VisionSubsystem(TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer, Supplier<Angle> rollSupplier, Supplier<Angle> pitchSupplier, Limelight... limelights){
        this.limelights = Arrays.asList(limelights);
        this.visionMeasurementConsumer = visionMeasurementConsumer;
        CameraMountEstimation.publishCameraMountEstimationCommands(this::applyEstimatedCameraOffsets, this::saveAppliedCameraOffsets);
    }

    @Override
    public void subsystemPeriodic() {
        for (Limelight limelight : limelights) {
            limelight.getEstimatedRobotPoseMegaTag1()
                .ifPresent(positionMeasurement -> {
                    processVisionMeasurement(positionMeasurement);
                }
            );
        }
    }

    public void processVisionMeasurement(Limelight.EstimatedRobotPose pose) {
        Logger.recordOutput("Vision/" + pose.camera().getName() + " Position", pose.poseEstimate().pose);

        // Get all tag IDs used in the estimation and log
        int[] tagIDs = Arrays.asList(pose.poseEstimate().rawFiducials).stream().mapToInt(fiducial -> fiducial.id).toArray();
        Logger.recordOutput("Vision/ " + pose.camera().getName() + " IDs Seen", tagIDs);

        Logger.recordOutput("Vision/" + pose.camera().getName() + " Timestamp", pose.poseEstimate().timestampSeconds);
        visionMeasurementConsumer.accept(pose.poseEstimate().pose, pose.poseEstimate().timestampSeconds, VisionConstants.MEGATAG2_STANDARD_DEVIATIONS);

        CameraMountEstimation.estimateMountPositions(pose);
    }

    public void applyEstimatedCameraOffsets() {
        for (Limelight limelight : limelights) {
            limelight.applyEstimatedCameraOffset();
        }
    }

    public void saveAppliedCameraOffsets() {
        for (Limelight limelight : limelights) {
            limelight.saveAppliedCameraOffset();
        }
    }
}