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

import com.jme3.bounding.BoundingBox;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.collision.shapes.SphereCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import com.jme3.system.NativeLibraryLoader;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;

import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

/**
 * Simulation of the hopper fuel interactions. This uses a different physics engine 
 * than the rest of the robot simulation.  Coordinates +Z is forward, +Y is up and +X is right.
 */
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
    private static final float FUEL_RADIUS = 0.150f / 2f; // meters
    private static final float FUEL_MASS = 0.215f;  // kg 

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
    private final static float POLYCARBONATE_FRICTION = 0.3f;

    private final BoundingBox hopperSpillageBoundingBox;
    private List<Pose3d> hopperFuelPoses = Collections.emptyList();

    public HopperSimulation() {
        super(HopperSimulation.class.getSimpleName());

        // Create physics space with gravity pointing down
        physicsSpace = new PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT);
        physicsSpace.setGravity(new Vector3f(0f, -9.81f, 0f));

        // create surfaces of the hopper
        physicsSpace.addCollisionObject(createHopperFloor());
        physicsSpace.addCollisionObject(createHopperFrontWall());
        physicsSpace.addCollisionObject(createHopperBackWall());
        physicsSpace.addCollisionObject(createHopperSideWall(true));
        physicsSpace.addCollisionObject(createHopperSideWall(false));

        // create bounding box for fuel spillage
        hopperSpillageBoundingBox = createHopperSpillageBoundingBox();


    }

    /**
     * Periodically updates the simulation.
     */
    @Override
    public void simulationPeriodic() {
        // Step the physics simulation (20ms timestep for 50Hz update rate)
        physicsSpace.update(0.02f);

        // Get robot pose for coordinate transformation
        Pose3d robotPose3d = new Pose3d(Arena2026Rebuilt.getInstance().getRobotPose());
        
        // Check for fuel that has escaped the hopper bounding box and build poses list
        List<PhysicsRigidBody> escapedFuel = new ArrayList<>();
        List<Pose3d> poses = new ArrayList<>();
        for (PhysicsRigidBody fuel : fuelBodies) {
            Vector3f location = fuel.getPhysicsLocation(null);
            if (hopperSpillageBoundingBox.contains(location)) {
                // Fuel is within the hopper spillage bounding box (add to poses list)
                poses.add(getFuelPose(location, robotPose3d));
            } else {
                // Fuel has escaped the hopper spillage bounding box (add to escaped fuel list)
                escapedFuel.add(fuel);
            }
        }
        // available for display
        hopperFuelPoses = Collections.unmodifiableList(poses);

        // Remove escaped fuel from hopper and add back to maple-sim
        for (PhysicsRigidBody fuel : escapedFuel) {
            // add back to field
            Arena2026Rebuilt.getInstance().addGamePieceProjectile(convert2FuelOnFly(fuel, robotPose3d));
            // remove from hopper simulation
            physicsSpace.removeCollisionObject(fuel);
            fuelBodies.remove(fuel);
        }
    }

    private Pose3d getFuelPose(Vector3f fuelLocation, Pose3d robotPose3d) {
        // Convert from hopper coordinates to robot coordinates
        Translation3d robotRelative = new Translation3d(fuelLocation.z, -fuelLocation.x, fuelLocation.y);

        // Transform to field coordinates: rotate by robot heading, then add robot position
        return new Pose3d(robotPose3d.getTranslation().plus(robotRelative.rotateBy(robotPose3d.getRotation())), new Rotation3d());
    }

    /**
     * Adds escaped fuel back to maple-sim as an on-the-fly game piece.
     * The fuel is placed at its current field position with its current velocity.
     *
     * @param fuel the physics body of the escaped fuel
     */
    private RebuiltFuelOnFly convert2FuelOnFly(PhysicsRigidBody fuel, Pose3d robotPose3d) {

        // Convert from hopper coordinates to robot coordinates
        Vector3f hopperLocation = fuel.getPhysicsLocation(null);
        Translation3d robotRelative = new Translation3d(hopperLocation.z, -hopperLocation.x, hopperLocation.y);
        Translation3d fieldPosition = robotPose3d.getTranslation().plus(robotRelative.rotateBy(robotPose3d.getRotation()));

        // Convert velocity from hopper to robot coordinates, then to field coordinates
        Vector3f hopperVelocity = fuel.getLinearVelocity(null);
        Translation3d robotRelativeVelocity = new Translation3d(hopperVelocity.z, -hopperVelocity.x, hopperVelocity.y);
        Translation3d fieldVelocity = robotRelativeVelocity.rotateBy(robotPose3d.getRotation());

        // Create the on-the-fly fuel projectile
        // Use field 2D position, zero offset from robot, and the vertical velocity component
        Translation2d fieldPosition2d = new Translation2d(fieldPosition.getX(), fieldPosition.getY());
        double horizontalSpeed = Math.hypot(fieldVelocity.getX(), fieldVelocity.getY());
        double verticalSpeed = fieldVelocity.getZ();
        double launchAngle = Math.atan2(verticalSpeed, horizontalSpeed);

        // Ensure fuel is not placed below the floor
        double height = Math.max(fieldPosition.getZ(), FUEL_RADIUS);

        return new RebuiltFuelOnFly(
            fieldPosition2d,
            new Translation2d(), // no offset, already at field position
            new ChassisSpeeds(), // no chassis contribution
            new Rotation2d(Math.atan2(fieldVelocity.getY(), fieldVelocity.getX())), // direction of travel
            Meters.of(height), // height (clamped to floor)
            MetersPerSecond.of(Math.hypot(horizontalSpeed, verticalSpeed)), // total speed
            Degrees.of(Math.toDegrees(launchAngle)) // launch angle
        );
    }


    /**
     * Creates a bounding box representing the volume in which fuel can spill from the hopper.
     * This is not a collision object and is used for detecting fuel spillage.  The height of
     * the bounding box extends from the floor to well above the rim of the hopper.
     * 
     * @return the bounding box for fuel spillage
     */
    private BoundingBox createHopperSpillageBoundingBox() {
        return new BoundingBox(new Vector3f(
            // center from left to right
            0f, 
            // halfway up the top plane
            TOP_PLANE_HEIGHT, 
            // center from front to back
            CENTER_Z), 
            // hopper width
            WIDTH, 
            // hopper height
            TOP_PLANE_HEIGHT * 2f, 
            // hopper length
            LENGTH);
    }
    /**
     * creates a rigid body for the floor and adds it to the physics space given the defined slope and dimensions
     */
    private PhysicsRigidBody createHopperFloor() {
        
        // Create the box shape for the floor
        BoxCollisionShape floorShape = new BoxCollisionShape(
            // width of the hopper
            WIDTH / 2f, 
            // thickness of the material
            WALL_THICKNESS / 2f, 
            // length of the floor adjusted for slope
            LENGTH / (float) Math.cos(FLOOR_SLOPE_ANGLE) / 2f 
        );
        
        // Create the rigid body for the floor (polycarbonate friction)
        PhysicsRigidBody floor = new PhysicsRigidBody(floorShape, 0f);
        floor.setFriction(POLYCARBONATE_FRICTION);

        // Set the position and slope of the floor
        floor.setPhysicsLocation(new Vector3f(
            // center position
            0f, 
            // centered half way between front and back floor
            (FRONT_FLOOR_Y + BACK_FLOOR_Y) / 2f, 
            // centered between front and back walls
            CENTER_Z));
        floor.setPhysicsRotation(new Quaternion().fromAngles(FLOOR_SLOPE_ANGLE, 0f, 0f));
        
        return floor;
    }

    private PhysicsRigidBody createHopperFrontWall() {

        // Create the box shape for the front wall
        BoxCollisionShape frontWallShape = new BoxCollisionShape(
            // width of the front wall
            WIDTH / 2f, 
            // height of the front wall
            FRONT_WALL_HEIGHT / 2f, 
            // thickness of the front wall
            WALL_THICKNESS / 2f);

        // Create the rigid body for the front wall
        PhysicsRigidBody frontWall = new PhysicsRigidBody(frontWallShape, 0f);
        frontWall.setFriction(POLYCARBONATE_FRICTION);

        // Set the position of the front wall
        frontWall.setPhysicsLocation(new Vector3f(
            // center position
            0f, 
            // centered half way between floor and top of wall
            FRONT_FLOOR_Y + FRONT_WALL_HEIGHT / 2f, 
            // just forward of center of robot
            FRONT_WALL_Z));

        return frontWall;
    }

    private PhysicsRigidBody createHopperBackWall() {
        
        // create the box shape for the back wall
        BoxCollisionShape backWallShape = new BoxCollisionShape(
            // width of the back wall
            WIDTH / 2f, 
            // height of the back wall
            BACK_WALL_HEIGHT / 2f,
            // thickness of the back wall
            WALL_THICKNESS / 2f);

        // Create the rigid body for the back wall
        PhysicsRigidBody backWall = new PhysicsRigidBody(backWallShape, 0f);
        backWall.setFriction(POLYCARBONATE_FRICTION);

        // Set the position of the back wall
        backWall.setPhysicsLocation(new Vector3f(
            // center position
            0f, 
            // centered half way between floor and top of wall
            BACK_FLOOR_Y + BACK_WALL_HEIGHT / 2f,
            // all the way back
            BACK_WALL_Z));

        return backWall;
    }

    private PhysicsRigidBody createHopperSideWall(boolean isRightSide) {

        // Create the box shape for the side wall
        BoxCollisionShape sideWallShape = new BoxCollisionShape(
            // thickness of the side wall
            WALL_THICKNESS / 2f, 
            // height of the side wall
            FRONT_WALL_HEIGHT / 2f, 
            // length of the side wall
            LENGTH / 2f);

        // Create the rigid body for the side wall
        PhysicsRigidBody sideWall = new PhysicsRigidBody(sideWallShape, 0f);
        sideWall.setFriction(POLYCARBONATE_FRICTION);

        // set the position of the side wall
        sideWall.setPhysicsLocation(new Vector3f(
            // left or right of center
            isRightSide ? WIDTH / 2f : -WIDTH / 2f, 
            // centered half way between floor and top of wall
            FRONT_FLOOR_Y + FRONT_WALL_HEIGHT / 2f,
            // centered between front and back walls
            CENTER_Z));

        return sideWall;

    }

    /**
     * Adds a fuel game piece to the hopper at the specified location.
     *
     * @param location the starting location for the fuel in hopper coordinates
     * @return the PhysicsRigidBody representing the fuel
     */
    private PhysicsRigidBody addFuel(Vector3f location) {
        SphereCollisionShape fuelShape = new SphereCollisionShape(FUEL_RADIUS);
        PhysicsRigidBody fuel = new PhysicsRigidBody(fuelShape, FUEL_MASS);
        fuel.setPhysicsLocation(location);
        physicsSpace.addCollisionObject(fuel);
        fuelBodies.add(fuel);
        return fuel;
    }

    /**
     * Adds a fuel game piece to the hopper from a field-relative pose (maple-sim coordinates).
     * Transforms the pose from field coordinates to hopper coordinates using the robot's current pose.
     *
     * @param fieldPosition the fuel position in field coordinates (from maple-sim)
     */
    public void addFuel(Translation3d robotRelative) {

        // Convert from robot coordinates (X forward, Y left, Z up) to hopper coordinates (Z forward, X right, Y up)
        // Robot X -> Hopper Z, Robot Y -> Hopper -X, Robot Z -> Hopper Y
        Vector3f hopperLocation = new Vector3f(
                (float) -robotRelative.getY(),  // robot Y (left) -> hopper -X (right)
                (float) robotRelative.getZ(),   // robot Z (up) -> hopper Y (up)
                (float) robotRelative.getX()    // robot X (forward) -> hopper Z (forward)
        );

        addFuel(hopperLocation);
    }

    /**
     * Initializes the hopper with 8 fuel game pieces for autonomous mode.
     */
    public void initializeHopperForAuto() {
        
        // Remove existing fuel game pieces from the physics space
        /*
        for (PhysicsRigidBody fuel : fuelBodies) {
            physicsSpace.removeCollisionObject(fuel);
        }
        fuelBodies.clear();
        */

        // Add 8 new fuel game pieces at random positions within the hopper
        for (int i = 0; i < 8; i++) {
            Vector3f center = new Vector3f(RANDOM.nextFloat(-0.2f, 0.2f), TOP_PLANE_HEIGHT, CENTER_Z);
            addFuel(center);
        }
    }

    /**
     * Gets the poses of all fuel game pieces in the hopper, transformed to field coordinates.
     *
     * @return immutable list of Pose3d representing each fuel's current position and orientation in field space
     */
    public List<Pose3d> getHopperFuel() {
        return hopperFuelPoses;
    }


}
