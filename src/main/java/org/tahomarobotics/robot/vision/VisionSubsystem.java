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
import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.tahomarobotics.robot.Robot;
import org.tahomarobotics.robot.util.AbstractSubsystem;
import org.tahomarobotics.robot.util.Identity;
import org.tahomarobotics.robot.util.TriConsumer;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

public class VisionSubsystem extends AbstractSubsystem {

    private final List<Limelight> limelights;

    private final TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer;
    public final VisionSimulation simulation;

    VisionSubsystem(TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer, Supplier<Rotation2d> chassisHeadingSupplier) {
        this(visionMeasurementConsumer, createLimelights(chassisHeadingSupplier));
    }

    private static Limelight[] createLimelights(Supplier<Rotation2d> chassisHeadingSupplier) {
        return switch (Identity.getIdentity()) {
            case BEARODACTYL, SIMULATION -> new Limelight[] {
                new Limelight(VisionConstants.ANGLED_BEARODACTYL_CAMERA, chassisHeadingSupplier)
            };
            case COMP_BOT_B -> new Limelight[] {
                new Limelight(VisionConstants.ANGLED_CAMERA, chassisHeadingSupplier),
                new Limelight(VisionConstants.FLAT_CAMERA, chassisHeadingSupplier)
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
                .ifPresent(headingMeasurement -> {
                    limelight.getEstimatedRobotPoseMegaTag2()
                        .ifPresent(positionMeasurement ->
                            processVisionMeasurement(headingMeasurement, positionMeasurement)
                        );
                }
            );

            if (Robot.isSimulation()) {
                limelight.publishCameraPose();

                var mt1Pose = limelight.getEstimatedRobotPoseMegaTag1();
                var mt2Pose = limelight.getEstimatedRobotPoseMegaTag2();

                if (mt1Pose.isPresent() && mt2Pose.isPresent()) {
                    var headingMeasurement = mt1Pose.get();
                    var positionMeasurement = mt2Pose.get();

                    limelight.publishTargets(positionMeasurement);
                    processVisionMeasurement(headingMeasurement, positionMeasurement);
                }
            }
        }
    }

    public void processVisionMeasurement(Limelight.EstimatedRobotPose mt1Pose, Limelight.EstimatedRobotPose mt2Pose) {
        Logger.recordOutput("Vision/" + mt1Pose.camera().getName() + "/MegaTag1/Position", mt1Pose.poseEstimate().pose);
        Logger.recordOutput("Vision/" + mt2Pose.camera().getName() + "/MegaTag2/Position", mt2Pose.poseEstimate().pose);

        // Get all tag IDs used in the estimation and log
        int[] tagIDs = Arrays.asList(mt2Pose.poseEstimate().rawFiducials).stream().mapToInt(fiducial -> fiducial.id).toArray();
        Logger.recordOutput("Vision/" + mt2Pose.camera().getName() + "/IDs Seen", tagIDs);

        Logger.recordOutput("Vision/" + mt1Pose.camera().getName() + "/Timestamp", mt2Pose.poseEstimate().timestampSeconds);

        Pose2d integratedPose = new Pose2d(
            mt2Pose.poseEstimate().pose.getTranslation(),
            mt1Pose.poseEstimate().pose.getRotation());

        Vector<N3> standardDeviations = RobotModeTriggers.disabled().getAsBoolean()
            ? VisionConstants.DISABLED_STANDARD_DEVIATIONS
            : VisionConstants.ENABLED_STANDARD_DEVIATIONS;        

        visionMeasurementConsumer.accept(integratedPose, mt2Pose.poseEstimate().timestampSeconds, standardDeviations);

        var integratedPoseEstimate = new LimelightHelpers.PoseEstimate(
            integratedPose,
            mt2Pose.poseEstimate().timestampSeconds,
            mt2Pose.poseEstimate().latency,
            mt2Pose.poseEstimate().tagCount,
            mt2Pose.poseEstimate().tagSpan,
            mt2Pose.poseEstimate().avgTagDist,
            mt2Pose.poseEstimate().avgTagArea,
            mt2Pose.poseEstimate().rawFiducials,
            mt2Pose.poseEstimate().isMegaTag2);

        Limelight.EstimatedRobotPose integratedEstimatedRobotPose = new Limelight.EstimatedRobotPose(
            integratedPoseEstimate,
            mt1Pose.camera(),
            standardDeviations);
        CameraMountEstimation.estimateMountPositions(integratedEstimatedRobotPose);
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