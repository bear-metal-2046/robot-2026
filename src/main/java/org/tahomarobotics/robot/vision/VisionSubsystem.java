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
import java.util.HashMap;
import java.util.List;
import java.util.function.BooleanSupplier;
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
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public class VisionSubsystem extends AbstractSubsystem {

    private final List<Limelight> limelights;

    private final TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer;
    private final BooleanSupplier isChassisStoppedSupplier;

    public final VisionSimulation simulation;

    private final HashMap<String, Integer> failedUpdates = new HashMap<>();

    VisionSubsystem(TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer,
            Supplier<Rotation2d> chassisHeadingSupplier,
            BooleanSupplier isChassisStoppedSupplier) {
        this(visionMeasurementConsumer, isChassisStoppedSupplier, createLimelights(chassisHeadingSupplier));
    }

    private static Limelight[] createLimelights(Supplier<Rotation2d> chassisHeadingSupplier) {
        return switch (Identity.getIdentity()) {
            case BEARODACTYL, SIMULATION -> new Limelight[] {
                new Limelight(VisionConstants.ANGLED_BEARODACTYL_CAMERA, chassisHeadingSupplier)
            };
            case HINDENBEARG_MK2 -> new Limelight[] {
                new Limelight(VisionConstants.ANGLED_HINDENBEARG_CAMERA, chassisHeadingSupplier)
//                new Limelight(VisionConstants.LEFT_HINDENBEARG_CAMERA, chassisHeadingSupplier),
//                new Limelight(VisionConstants.RIGHT_HINDENBEARG_CAMERA, chassisHeadingSupplier)
            };
        };
    }

    private VisionSubsystem(TriConsumer<Pose2d, Double, Vector<N3>> visionMeasurementConsumer,
            BooleanSupplier isChassisStoppedSupplier,
            Limelight... limelights) {
        this.limelights = Arrays.asList(limelights);
        this.visionMeasurementConsumer = visionMeasurementConsumer;
        this.isChassisStoppedSupplier = isChassisStoppedSupplier;

        CameraMountEstimation.publishCameraMountEstimationCommands(this::applyEstimatedCameraOffsets,
                this::saveAppliedCameraOffsets);

        this.simulation = Robot.isSimulation() ? new VisionSimulation(this.limelights) : null;

        for (Limelight limelight : limelights) {
            org.tinylog.Logger.info("Registered Limelight camera: {}", limelight.getName());
            failedUpdates.put(limelight.getName(), 0);
        }

        List<String> limelightNames = this.limelights.stream().map(Limelight::getName).toList();
        registerSystemCheckRoutine("Limelight System Check", () -> limelightSystemCheckCommand(limelightNames));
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
        String cameraName = mt1Pose.camera().getName();
        Logger.recordOutput("Vision/" + cameraName + "/MegaTag1/Position", mt1Pose.poseEstimate().pose);
        Logger.recordOutput("Vision/" + cameraName + "/MegaTag2/Position", mt2Pose.poseEstimate().pose);

        // Get all tag IDs used in the estimation and log
        int[] tagIDs = Arrays.asList(mt2Pose.poseEstimate().rawFiducials).stream().mapToInt(fiducial -> fiducial.id).toArray();
        Logger.recordOutput("Vision/" + cameraName + "/IDs Seen", tagIDs);

        double avgAmbiguity = Arrays.stream(mt1Pose.poseEstimate().rawFiducials).mapToDouble(fiducial -> fiducial.ambiguity).average().orElse(0.0);
        Logger.recordOutput("Vision/" + cameraName + "/Tag Ambiguities", Arrays.stream(mt1Pose.poseEstimate().rawFiducials).mapToDouble(fiducial -> fiducial.ambiguity).toArray());
        Logger.recordOutput("Vision/" + cameraName + "/Avg Tag Ambiguity", avgAmbiguity);

        Logger.recordOutput("Vision/" + cameraName + "/Timestamp", mt2Pose.poseEstimate().timestampSeconds);

        if (avgAmbiguity > 0.5) {
            int failedUpdatesCount = failedUpdates.get(cameraName);
            Logger.recordOutput("Vision/" + cameraName + "/Failed Updates", failedUpdatesCount);
            failedUpdates.put(cameraName, failedUpdatesCount + 1);
            return;
        }

        Pose2d integratedPose = new Pose2d(
            mt2Pose.poseEstimate().pose.getTranslation(),
            mt1Pose.poseEstimate().pose.getRotation());

        // If the robot is disabled or the chassis is stopped, reconverge MegaTag1 heading
        // Otherwise don't trust vision heading
        Vector<N3> standardDeviations = RobotModeTriggers.disabled().getAsBoolean() || isChassisStoppedSupplier.getAsBoolean()
            ? VisionConstants.RECONVERGE_MEGATAG1_HEADING_STANDARD_DEVIATIONS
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
    
    private Command limelightSystemCheckCommand(List<String> limelightNames) {
        final HashMap<String, Integer> limelightHeartbeatCounts = new HashMap<>();
        for (String names : limelightNames) {
            limelightHeartbeatCounts.put(names, 0);
        }

        return Commands.sequence(
            Commands.runOnce(() -> {
                for (String names : limelightNames) {
                    limelightHeartbeatCounts.put(names, 0);
                    SmartDashboard.putBoolean("Limelight/" + names + " heartbeat good", false);
                }
                SmartDashboard.putBoolean("Limelight SystemCheck Good", false);
            }),

            Commands.run(() -> {
                for (String limelightName : limelightNames) {
                    try {
                        double heartbeat = LimelightHelpers.getHeartbeat(limelightName);
                        if (heartbeat > 0) {
                            limelightHeartbeatCounts.put(limelightName, limelightHeartbeatCounts.getOrDefault(limelightName, 0) + 1);
                        }
                    } catch (Exception e) {
                        org.tinylog.Logger.info("{} vitals not detected </3", limelightName);
                    }
                }
            }).withTimeout(2.0)//i think this is long enough?
                    .finallyDo(() -> {
                         for (String limelightName : limelightNames) {
                            if (limelightHeartbeatCounts.getOrDefault(limelightName, 0) > 0) {
                               org.tinylog.Logger.info("{} vitals detected <3", limelightName);
                               SmartDashboard.putBoolean(limelightName + " good", true);
                            } else {
                                SmartDashboard.putBoolean(limelightName + " good", false);
                            }
                        }
                    }),




            Commands.runOnce(() -> {
                boolean allLimelightsGood = true;
                for (String limelightName : limelightNames) {
                    int count = limelightHeartbeatCounts.getOrDefault(limelightName, 0);
                    boolean heartbeatsGood = count > 0;
                    SmartDashboard.putBoolean("Limelight/" + limelightName + " heartbeat good", heartbeatsGood);
                    if (!heartbeatsGood) {
                        org.tinylog.Logger.error("{} failed heartbeat check </3", limelightName);
                        allLimelightsGood = false;
                    }
                }
                SmartDashboard.putBoolean("Limelight SystemCheck Good", allLimelightsGood);
            }).withName("Limelight SystemCheck"));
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