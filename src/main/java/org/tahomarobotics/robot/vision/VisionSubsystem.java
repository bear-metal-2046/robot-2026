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
package org.tahomarobotics.robot.vision;

import static edu.wpi.first.units.Units.Amps;

import java.util.Arrays;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.Identity;
import org.tahomarobotics.robot.util.TriConsumer;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;

public class VisionSubsystem extends AbstractSubsystem {

    private final List<Limelight> limelights;

    private final TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer;
    public final VisionSimulation simulation;

    VisionSubsystem(TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer) {
        this(visionMeasurementConsumer, createLimelights());
    }

    private static Limelight[] createLimelights() {
        return switch (Identity.getIdentity()) {
            case BEARODACTYL, SIMULATION -> new Limelight[] {
                new Limelight(VisionConstants.ANGLED_BEARODACTYL_CAMERA)
            };
            case COMP_BOT_B -> new Limelight[] {
                new Limelight(VisionConstants.ANGLED_CAMERA),
                new Limelight(VisionConstants.FLAT_CAMERA)
            };
        };
    }

    private VisionSubsystem(TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer,
            Limelight... limelights) {
        this.limelights = Arrays.asList(limelights);
        this.visionMeasurementConsumer = visionMeasurementConsumer;
        CameraMountEstimation.publishCameraMountEstimationCommands(this::applyEstimatedCameraOffsets,
                this::saveAppliedCameraOffsets);

        this.simulation = Robot.isSimulation() ? new VisionSimulation(this.limelights) : null;

        SmartDashboard.putData("Seed Vision Heading", Commands.runOnce(this::useVisionHeading));
        SmartDashboard.putData("Stop Seeding Vision Heading", Commands.runOnce(this::useIMUHeading));
    }

    @Override
    public void subsystemPeriodic() {
        for (Limelight limelight : limelights) {
            limelight.cameraPeriodic();

            limelight.getEstimatedRobotPoseMegaTag1()
                .ifPresent(positionMeasurement -> {
                    processVisionMeasurement(positionMeasurement);
                }
            );

            if (Robot.isSimulation()) {
                limelight.publishCameraPose();

                var estimatedPose = limelight.getEstimatedRobotPoseMegaTag1();
                if (estimatedPose.isPresent()) {
                    var p = estimatedPose.get();
                    limelight.publishTargets(p);
                    processVisionMeasurement(p);
                }
            }
        }
    }

    public void processVisionMeasurement(Limelight.EstimatedRobotPose pose) {
        Logger.recordOutput("Vision/" + pose.camera().getName() + "/Position", pose.poseEstimate().pose);

        // Get all tag IDs used in the estimation and log
        int[] tagIDs = Arrays.asList(pose.poseEstimate().rawFiducials).stream().mapToInt(fiducial -> fiducial.id).toArray();
        Logger.recordOutput("Vision/" + pose.camera().getName() + "/IDs Seen", tagIDs);

        Logger.recordOutput("Vision/" + pose.camera().getName() + "/Timestamp", pose.poseEstimate().timestampSeconds);
        visionMeasurementConsumer.accept(pose.poseEstimate().pose, pose.poseEstimate().timestampSeconds, VisionConstants.MEGATAG2_STANDARD_DEVIATIONS);

        CameraMountEstimation.estimateMountPositions(pose);
    }

    public void useVisionHeading() {
        for (Limelight limelight : limelights) {
            limelight.useVisionHeading();
        }
    }

    public void useIMUHeading() {
        for (Limelight limelight : limelights) {
            limelight.useIMUHeading();
        }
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

    public VisionSimulation getSimulation() {
        return simulation;
    }

    @Override
    public Current getTotalCurrent() {
        return Amps.of(0);
    }
}