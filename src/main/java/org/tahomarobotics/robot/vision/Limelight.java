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

import java.util.Optional;

import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Angle;
import static edu.wpi.first.units.Units.Degrees;

import org.tahomarobotics.robot.vision.VisionConstants.CameraConfiguration;

public class Limelight {

    // --- Fields and Constants ---
    public final CameraConfiguration config;

    // --- Constructor ---


    public Limelight(CameraConfiguration config) {
        this.config = config;
        setCameraOffset(config.offset());
    }

    public Optional<EstimatedRobotPose> getEstimatedRobotPoseMegaTag1() {
        LimelightHelpers.PoseEstimate mt1 = LimelightHelpers.getBotPoseEstimate_wpiBlue(config.name());

        if (mt1 == null || mt1.tagCount <= 0) {
            return Optional.empty();
        }
        return Optional.of(new EstimatedRobotPose(mt1, this, VisionConstants.MEGATAG1_STANDARD_DEVIATIONS));
    }

    public Optional<EstimatedRobotPose> getEstimatedRobotPoseMegaTag2() {
        Optional<EstimatedRobotPose> mt1 = getEstimatedRobotPoseMegaTag1();
        if (!mt1.isPresent()) {
            return Optional.empty();
        }

        Angle yaw = mt1.get().poseEstimate().pose.getRotation().getMeasure();
        LimelightHelpers.SetRobotOrientation(config.name(), yaw.in(Degrees), 0, 0, 0, 0, 0);

        LimelightHelpers.PoseEstimate mt2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(config.name());

        if (mt2 == null || mt2.tagCount <= 0) {
            return Optional.empty();
        }
        return Optional.of(new EstimatedRobotPose(mt2, this, VisionConstants.MEGATAG2_STANDARD_DEVIATIONS));
    }

    public void setCameraOffset(Transform3d cameraOffset){
        LimelightHelpers.setCameraPose_RobotSpace(
                config.name(),
                cameraOffset.getX(),
                cameraOffset.getY(),
                cameraOffset.getZ(),
                cameraOffset.getRotation().getX(),
                cameraOffset.getRotation().getY(),
                cameraOffset.getRotation().getZ()
        );
    }

    public record EstimatedRobotPose(LimelightHelpers.PoseEstimate poseEstimate, Limelight camera, Vector<N3> stdDevs) {}

    public String getName() {
        return config.name();
    }
}
