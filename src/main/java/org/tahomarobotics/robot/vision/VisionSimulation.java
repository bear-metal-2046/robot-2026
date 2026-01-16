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

import java.util.List;
import org.dyn4j.dynamics.Body;
import org.dyn4j.dynamics.BodyFixture;
import org.dyn4j.geometry.Ray;
import org.dyn4j.geometry.Vector2;
import org.dyn4j.world.DetectFilter;
import org.dyn4j.world.World;
import org.dyn4j.world.result.RaycastResult;
import org.ironmaple.utils.mathutils.GeometryConvertor;
import org.tahomarobotics.robot.sim.AbstractSimulation;
import org.tahomarobotics.robot.sim.Arena2026Rebuilt;
import org.tahomarobotics.robot.vision.VisionConstants.CameraConfiguration;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.IntegerEntry;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringEntry;

import org.photonvision.PhotonCamera;
import org.photonvision.simulation.*;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class VisionSimulation extends AbstractSimulation {

    private static final int FUEL_ID = -20;

    private static final double FUEL_RADIUS = Units.inchesToMeters(5.91) / 2.0;
    private static final double APRIL_TAG_THICKNESS = 0.01;

    private static final AprilTagFieldLayout APRIL_TAG_LAYOUT = VisionConstants.APRIL_TAG_LAYOUT;

    private final Arena2026Rebuilt arena;
    private final VisionSystemSim aprilTagSimulation;

    VisionSimulation(List<Limelight> limelights) {
        super("Vision Simulation");

        arena = Arena2026Rebuilt.getInstance();
        aprilTagSimulation = new VisionSystemSim("aprilTagSimulation");
        for (Limelight limelight : limelights) {
            addAprilTagCamera(limelight);
        }
    }

    /**
     * add april-tag camera (photonVision) to sim
     */
    private void addAprilTagCamera(Limelight limelight) {
        CameraConfiguration config = limelight.getCameraConfiguration();
        SimCameraProperties props = new SimCameraProperties();
        // TODO: SimConstants.OV9782_CAMERA_PROPERTIES
        props.setCalibration(1280, 720, Rotation2d.fromDegrees(120));
        LimelightCameraSim cameraSim = new LimelightCameraSim(limelight.getName(), props, APRIL_TAG_LAYOUT);
        cameraSim.enableProcessedStream(false);
        cameraSim.enableRawStream(false);
        aprilTagSimulation.addCamera(cameraSim, config.offset());
    }

    /**
     * update and process vision targets
     */
    @Override
    public void simulationPeriodic() {
        // update and process targets
        aprilTagSimulation.update(arena.getRobotPose());
    }

    /**
     * -----------------------------------------------------------------------------------------------------------
     * CameraSim extends the PhotonCameraSim to take into account obstruction on the
     * field. Since
     * MapleSim is a 2D physics' engine, a little trigonometry can determine if it
     * can see over the reef or under
     * the stacked algae. Initial obstruction are found by ray casting the 2d
     * outlines on the floor.
     */
    private static class CameraSim extends PhotonCameraSim {
        private final World<Body> world;

        public CameraSim(PhotonCamera camera, SimCameraProperties props, AprilTagFieldLayout layout) {
            super(camera, props, layout);
            world = Arena2026Rebuilt.getInstance().getWorld();
        }

        @Override
        public boolean canSeeTargetPose(Pose3d camPose, VisionTargetSim target) {
            return super.canSeeTargetPose(camPose, target) && isObstructionFree(camPose, target);
        }

        /**
         * This function uses an extended MapleSim arena since the original didn't
         * expose the physics' engine.
         */
        private boolean isObstructionFree(Pose3d camPose, VisionTargetSim target) {
            Translation2d cam = camPose.toPose2d().getTranslation();
            Translation2d tar = target.getPose().toPose2d().getTranslation();
            Translation2d cam2tar = tar.minus(cam);

            double distanceToTarget = cam2tar.getNorm() -
                    switch (target.fiducialID) {
                        case FUEL_ID -> FUEL_RADIUS;
                        default -> APRIL_TAG_THICKNESS;
                    };

            Rotation2d angleToTarget = cam2tar.getAngle();

            // create a Ray starting from camera in the direction of the target
            Vector2 start = GeometryConvertor.toDyn4jVector2(cam);
            Vector2 direction = new Vector2(angleToTarget.getCos(), angleToTarget.getSin());
            DetectFilter<Body, BodyFixture> filter = new DetectFilter<>(false, false, null);
            Ray ray = new Ray(start, direction);

            // This ray should always return a distance since the field is a rectangle
            RaycastResult<Body, BodyFixture> results = world.raycastClosest(ray, 0d, filter);
            if (results != null) {

                double rayDistance = results.getRaycast().getDistance();

                // check simple 2D distance to see if obstructed
                // shorter means the ray hit something in the way of the target, thus obstructed
                if (rayDistance < distanceToTarget) {

                    // now check if it wouldn't be blocked at different elevation
                    if (target.fiducialID > 0 && target.getPose().getZ() > 0.4) {
                        // non-reef april-tags
                        double heightAtObstruction = (target.getPose().getZ() - camPose.getZ()) / distanceToTarget
                                * rayDistance + camPose.getZ();
                        if (heightAtObstruction > 99d) { // TODO: should make real or remove
                            return true;
                        }
                    }
                    return false;
                }
            }

            return true;
        }
    }

    /**
     * -----------------------------------------------------------------------------------------------------------
     * Limelight only has a helper class and definitely not a simulation. This is
     * a limelight simulation based on PhotonCameraSim. This does coral detection
     * but could
     * do more.
     */
    private static class LimelightCameraSim extends CameraSim {

        private static final String CORAL = "coral";
        private static final String ALGAE = "algae";
        private final DoubleEntry yaw;
        private final DoubleEntry pitch;
        private final IntegerEntry targetVisible;
        private final StringEntry targetClass;

        public LimelightCameraSim(String name, SimCameraProperties prop, AprilTagFieldLayout tagLayout) {
            super(new PhotonCamera(name), prop, tagLayout);

            // set up the network table data based on the camera name
            NetworkTable networkTable = NetworkTableInstance.getDefault().getTable(name);
            yaw = networkTable.getDoubleTopic("tx").getEntry(0d);
            pitch = networkTable.getDoubleTopic("ty").getEntry(0d);
            targetVisible = networkTable.getIntegerTopic("tv").getEntry(0);
            targetClass = networkTable.getStringTopic("tdclass").getEntry("");
        }

        /**
         * publish target to network tables or clear visibility when null
         */
        private void publish(PhotonTrackedTarget target) {
            if (target == null) {
                targetVisible.set(0);
                return;
            }
            targetVisible.set(1);
            targetClass.set(target.fiducialId == FUEL_ID ? CORAL : ALGAE);
            pitch.set(-target.getPitch());
            yaw.set(-target.getYaw());
        }

        /**
         * Overridden to publish limelight data associated with object detection. The
         * objects are filter down to coral object by have a special fiducial ID which
         * were tagged when the coral targets were added to the simulation.
         */
        @Override
        public void submitProcessedFrame(PhotonPipelineResult result, long receiveTimestamp) {

            // publish the first CORAL found
            if (result.hasTargets()) {
                for (var target : result.getTargets()) {
                    if (target.fiducialId == FUEL_ID) {
                        publish(target);
                        return;
                    }
                }
            }
            publish(null);
        }

        long heartbeatCounter = 0;
        public void submitProcessedFrameOrig(PhotonPipelineResult result, long receiveTimestamp) {
            ts.latencyMillisEntry.set(result.metadata.getLatencyMillis(), receiveTimestamp);

            // Results are now dynamically sized, so let's guess 1024 bytes is big enough
            ts.resultPublisher.set(result, 1024);

            boolean hasTargets = result.hasTargets();
            ts.hasTargetEntry.set(hasTargets, receiveTimestamp);
            if (!hasTargets) {
                ts.targetPitchEntry.set(0.0, receiveTimestamp);
                ts.targetYawEntry.set(0.0, receiveTimestamp);
                ts.targetAreaEntry.set(0.0, receiveTimestamp);
                ts.targetPoseEntry.set(new Transform3d(), receiveTimestamp);
                ts.targetSkewEntry.set(0.0, receiveTimestamp);
            } else {
                var bestTarget = result.getBestTarget();

                ts.targetPitchEntry.set(bestTarget.getPitch(), receiveTimestamp);
                ts.targetYawEntry.set(bestTarget.getYaw(), receiveTimestamp);
                ts.targetAreaEntry.set(bestTarget.getArea(), receiveTimestamp);
                ts.targetSkewEntry.set(bestTarget.getSkew(), receiveTimestamp);

                var transform = bestTarget.getBestCameraToTarget();
                ts.targetPoseEntry.set(transform, receiveTimestamp);
            }

            ts.cameraIntrinsicsPublisher.set(prop.getIntrinsics().getData(), receiveTimestamp);
            ts.cameraDistortionPublisher.set(prop.getDistCoeffs().getData(), receiveTimestamp);

            ts.heartbeatPublisher.set(heartbeatCounter, receiveTimestamp);
            heartbeatCounter += 1;
        }

        public void publishMT1() {

            // 
            // entryName: botpose_wpiblue
            // key: tableName + "/botpose_wpiblue"


        }
    }
}
