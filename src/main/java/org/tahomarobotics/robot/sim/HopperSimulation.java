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
package org.tahomarobotics.robot.sim;

import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.collision.shapes.SphereCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import com.jme3.system.NativeLibraryLoader;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.Units;

import static edu.wpi.first.units.Units.Inches;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

public class HopperSimulation extends AbstractSimulation {

    // Load native Bullet physics library before any physics objects are created
    static {
        NativeLibraryLoader.loadNativeLibrary("bulletjme", true);
    }

    // Hopper dimensions in meters
    private static final float WIDTH = 0.45085f;           // X dimension
    private static final float LENGTH = 0.381f;            // Z dimension
    private static final float FRONT_WALL_HEIGHT = 0.333f;
    private static final float BACK_WALL_HEIGHT = 0.222f;
    private static final float TOP_PLANE_HEIGHT = 0.492f;  // Y height of top edge
    private static final float BACK_WALL_Z = -0.313f;      // Z position of back wall (toward back of robot)
    private static final float WALL_THICKNESS = 0.003f;

    // Fuel game piece properties
    private static final float FUEL_RADIUS = (float) Inches.of(5.91).in(Units.Meters) / 2f;
    private static final float FUEL_MASS = 0.235f;  // kg (approximate mass of a foam ball)

    // Derived positions
    private static final float FRONT_WALL_Z = BACK_WALL_Z + LENGTH;  // +0.068m (toward front of robot)
    private static final float CENTER_Z = (BACK_WALL_Z + FRONT_WALL_Z) / 2f;
    private static final float FRONT_FLOOR_Y = TOP_PLANE_HEIGHT - FRONT_WALL_HEIGHT;  // 0.159m
    private static final float BACK_FLOOR_Y = TOP_PLANE_HEIGHT - BACK_WALL_HEIGHT;    // 0.270m

    // Floor slope angle (tilted up toward back)
    private static final float FLOOR_SLOPE_ANGLE = (float) Math.atan2(
            BACK_FLOOR_Y - FRONT_FLOOR_Y, LENGTH);

    private final PhysicsSpace physicsSpace;
    private final List<PhysicsRigidBody> fuelBodies = new ArrayList<>();

    private final static Random RANDOM = new Random();

    public HopperSimulation() {
        super(HopperSimulation.class.getSimpleName());

        // Create physics space with gravity pointing down
        physicsSpace = new PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT);
        physicsSpace.setGravity(new Vector3f(0f, -9.81f, 0f));

        createFloorAndWalls();
    }

    private void createFloorAndWalls() {
        // Calculate floor dimensions accounting for slope
        float floorLength = LENGTH / (float) Math.cos(FLOOR_SLOPE_ANGLE);
        float floorCenterY = (FRONT_FLOOR_Y + BACK_FLOOR_Y) / 2f;

        // Create sloped floor
        BoxCollisionShape floorShape = new BoxCollisionShape(
                WIDTH / 2f, WALL_THICKNESS / 2f, floorLength / 2f);
        PhysicsRigidBody floor = new PhysicsRigidBody(floorShape, 0f);
        floor.setPhysicsLocation(new Vector3f(0f, floorCenterY, CENTER_Z));
        // Rotate floor around X axis to create slope (positive rotation tilts back up)
        Quaternion floorRotation = new Quaternion();
        floorRotation.fromAngles(FLOOR_SLOPE_ANGLE, 0f, 0f);
        floor.setPhysicsRotation(floorRotation);
        floor.setFriction(0.3f);
        physicsSpace.addCollisionObject(floor);

        // Side walls (+X and -X) - these need to be tall enough and follow the slope
        // Use the taller front wall height for full coverage
        float sideWallHeight = FRONT_WALL_HEIGHT;
        float sideWallCenterY = FRONT_FLOOR_Y + sideWallHeight / 2f;

        BoxCollisionShape sideWallShape = new BoxCollisionShape(
                WALL_THICKNESS / 2f, sideWallHeight / 2f, LENGTH / 2f);

        // Wall along +X edge (right side)
        PhysicsRigidBody wallXPos = new PhysicsRigidBody(sideWallShape, 0f);
        wallXPos.setPhysicsLocation(new Vector3f(WIDTH / 2f, sideWallCenterY, CENTER_Z));
        physicsSpace.addCollisionObject(wallXPos);

        // Wall along -X edge (left side)
        PhysicsRigidBody wallXNeg = new PhysicsRigidBody(sideWallShape, 0f);
        wallXNeg.setPhysicsLocation(new Vector3f(-WIDTH / 2f, sideWallCenterY, CENTER_Z));
        physicsSpace.addCollisionObject(wallXNeg);

        // Front wall (at -Z, taller)
        BoxCollisionShape frontWallShape = new BoxCollisionShape(
                WIDTH / 2f, FRONT_WALL_HEIGHT / 2f, WALL_THICKNESS / 2f);
        PhysicsRigidBody frontWall = new PhysicsRigidBody(frontWallShape, 0f);
        float frontWallCenterY = FRONT_FLOOR_Y + FRONT_WALL_HEIGHT / 2f;
        frontWall.setPhysicsLocation(new Vector3f(0f, frontWallCenterY, FRONT_WALL_Z));
        physicsSpace.addCollisionObject(frontWall);

        // Back wall (at +Z, shorter)
        BoxCollisionShape backWallShape = new BoxCollisionShape(
                WIDTH / 2f, BACK_WALL_HEIGHT / 2f, WALL_THICKNESS / 2f);
        PhysicsRigidBody backWall = new PhysicsRigidBody(backWallShape, 0f);
        float backWallCenterY = BACK_FLOOR_Y + BACK_WALL_HEIGHT / 2f;
        backWall.setPhysicsLocation(new Vector3f(0f, backWallCenterY, BACK_WALL_Z));
        physicsSpace.addCollisionObject(backWall);
    }

    public PhysicsSpace getPhysicsSpace() {
        return physicsSpace;
    }

    /**
     * Adds a fuel game piece to the hopper at the specified location.
     *
     * @param location the starting location for the fuel in robot-relative coordinates
     * @return the PhysicsRigidBody representing the fuel
     */
    public PhysicsRigidBody addFuel(Translation3d location) {
        SphereCollisionShape fuelShape = new SphereCollisionShape(FUEL_RADIUS);
        PhysicsRigidBody fuel = new PhysicsRigidBody(fuelShape, FUEL_MASS);
        fuel.setPhysicsLocation(new Vector3f(
                (float) location.getX(),
                (float) location.getY(),
                (float) location.getZ()));
        physicsSpace.addCollisionObject(fuel);
        fuelBodies.add(fuel);
        return fuel;
    }

    /**
     * Initializes the hopper with 8 fuel game pieces for autonomous mode.
     */
    public void initializeHopperForAuto() {
        
        for (int i = 0; i < 16; i++) {
            Translation3d center = new Translation3d(RANDOM.nextFloat(-0.2f, 0.2f), TOP_PLANE_HEIGHT, CENTER_Z);
            addFuel(center);
        }
    }

    /**
     * Gets the poses of all fuel game pieces in the hopper, transformed to field coordinates.
     *
     * @return list of Pose3d representing each fuel's current position and orientation in field space
     */
    public List<Pose3d> getHopperFuel() {
        Pose2d robotPose = Arena2026Rebuilt.getInstance().getRobotPose();
        Pose3d robotPose3d = new Pose3d(robotPose);

        List<Pose3d> poses = new ArrayList<>();
        for (PhysicsRigidBody fuel : fuelBodies) {
            Vector3f location = fuel.getPhysicsLocation(null);

            // Convert from hopper coordinates to robot coordinates
            // Hopper: X = left/right, Y = up, Z = front/back
            // Robot: X = forward, Y = left, Z = up
            Translation3d robotRelative = new Translation3d(location.z, -location.x, location.y);

            // Transform to field coordinates: rotate by robot heading, then add robot position
            poses.add(new Pose3d(robotPose3d.getTranslation().plus(robotRelative.rotateBy(robotPose3d.getRotation())), new Rotation3d()));
        }
        return poses;
    }

    @Override
    public void simulationPeriodic() {
        // Step the physics simulation (20ms timestep for 50Hz update rate)
        physicsSpace.update(0.02f);
    }

}
