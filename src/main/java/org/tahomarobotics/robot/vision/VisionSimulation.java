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

import java.util.Arrays;
import java.util.List;

import org.dyn4j.collision.Filter;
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
import org.tahomarobotics.robot.sim.CollectorIntakeSimulation;
import org.tahomarobotics.robot.vision.VisionConstants.CameraConfiguration;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.*;
import org.photonvision.targeting.PhotonPipelineResult;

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
        aprilTagSimulation.addAprilTags(APRIL_TAG_LAYOUT);
        
        for (Limelight limelight : limelights) {
            addAprilTagCamera(limelight);
        }
    }

    /**
     * add april-tag camera (photonVision) to sim
     */
    private void addAprilTagCamera(Limelight limelight) {
        CameraConfiguration config = limelight.getCameraConfiguration();
        LimelightCameraSim cameraSim = new LimelightCameraSim(limelight.getName(), VisionConstants.LL4_1280_800, APRIL_TAG_LAYOUT);
        cameraSim.enableProcessedStream(false);
        cameraSim.enableRawStream(false);
        aprilTagSimulation.addCamera(cameraSim, config.offset());
    }

    /**
     * update and process vision targets
     */
    @Override
    public void simulationPeriodic(int subFrame) {
        if (subFrame != 0) {
            return;
        }  
        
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
            Filter excludeIntakeFilter = new Filter() {
                @Override
                public boolean isAllowed(Filter filter) {
                    return filter != CollectorIntakeSimulation.COLLECTOR_INTAKE_FILTER;
                }
            };
            DetectFilter<Body, BodyFixture> filter = new DetectFilter<>(false, false, excludeIntakeFilter);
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
                        if (heightAtObstruction > 99d) { 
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
        
        private static final int START_OF_RAW_FIDUCIALS_IN_ARRAY = 11;
        private static final int TOTAL_ELEMENTS_PER_FIDUCIAL = 7;

        private final DoubleArrayPublisher megaTag1Publisher;
        private final DoubleArrayPublisher megaTag2Publisher;
        private final DoubleArrayPublisher rawFiducialsPublisher;

        public LimelightCameraSim(String name, SimCameraProperties prop, AprilTagFieldLayout tagLayout) {
            super(new PhotonCamera(name), prop, tagLayout);

            // set up the network table data based on the camera name
            megaTag1Publisher = NetworkTableInstance.getDefault()
                .getTable(name)
                .getDoubleArrayTopic("botpose_wpiblue")
                .publish();

            megaTag2Publisher = NetworkTableInstance.getDefault()
                .getTable(name)
                .getDoubleArrayTopic("botpose_orb_wpiblue")
                .publish();

            rawFiducialsPublisher = NetworkTableInstance.getDefault()
                .getTable(name)
                .getDoubleArrayTopic("rawfiducials")
                .publish();
        }

        /**
         * Overridden to publish limelight data associated with object detection. The
         * objects are filter down to coral object by have a special fiducial ID which
         * were tagged when the coral targets were added to the simulation.
         */
        @Override
        public void submitProcessedFrame(PhotonPipelineResult result, long receiveTimestamp) {

            double[] raw;
            
            if (result.hasTargets()) {

                raw = new double[START_OF_RAW_FIDUCIALS_IN_ARRAY + TOTAL_ELEMENTS_PER_FIDUCIAL * result.getTargets().size()];

                // publish 3d pose of robot, get from simulation
                Pose3d pose = new Pose3d(Arena2026Rebuilt.getInstance().getRobotPose());
                raw[0] = pose.getTranslation().getX();
                raw[1] = pose.getTranslation().getY();
                raw[2] = pose.getTranslation().getZ();
                raw[3] = Units.radiansToDegrees(pose.getRotation().getX());
                raw[4] = Units.radiansToDegrees(pose.getRotation().getY());
                raw[5] = Units.radiansToDegrees(pose.getRotation().getZ());

                // publish latency, tag count, span, dist and area
                raw[6] = 0d; // latency
                raw[7] = result.getTargets().size();
                raw[8] = 0d; // span
                raw[9] = 0d; // dist
                raw[10] = 0d; // area

                int j = START_OF_RAW_FIDUCIALS_IN_ARRAY;
                var targets = result.getTargets();
                for(int i = 0; i < targets.size(); i++) {
                    var target = targets.get(i);
                    raw[j++] = target.fiducialId;                           // id
                    raw[j++] = Units.radiansToDegrees(-target.getYaw());    // txnc
                    raw[j++] = Units.radiansToDegrees(-target.getPitch());  // tync
                    raw[j++] = target.getArea();                            // ta
                    raw[j++] = 0d;                                          // distToCamera
                    raw[j++] = 0d;                                          // distToRobot
                    raw[j++] = target.getPoseAmbiguity();                   // ambiguity
                }

            } else {
                // clear data
                raw = new double[START_OF_RAW_FIDUCIALS_IN_ARRAY];
                raw[0] = 0d;
                raw[1] = 0d;
                raw[2] = 0d;
                raw[3] = 0d;
                raw[4] = 0d;
                raw[5] = 0d;
                raw[6] = 0d;
                raw[7] = 0d;
                raw[8] = 0d;
                raw[9] = 0d;
                raw[10] = 0d;
            }

            megaTag1Publisher.set(raw);
            megaTag2Publisher.set(raw);
            rawFiducialsPublisher.set(Arrays.copyOfRange(raw, START_OF_RAW_FIDUCIALS_IN_ARRAY, raw.length));
        }
    }
}
