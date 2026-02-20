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
import com.jme3.bullet.collision.PhysicsCollisionEvent;
import com.jme3.bullet.collision.PhysicsCollisionListener;
import com.jme3.bullet.collision.PhysicsCollisionObject;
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
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Radians;

import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;
import org.tahomarobotics.robot.sim.ShooterGamePieceSimulation.ShooterPosition;
import org.tinylog.Logger;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.Queue;
import java.util.function.Supplier;

/**
 * Simulation of the hopper fuel interactions. This uses a different physics engine 
 * than the rest of the robot simulation.  Coordinates +Z is forward, +Y is up and +X is right.
 */
public class HopperGamePieceSimulation extends AbstractSimulation {

    // Load native Bullet physics library before any physics objects are created
    static {
        NativeLibraryLoader.loadNativeLibrary("bulletjme", true);
    }

    // Hopper dimensions in meters
    private static final float WIDTH = (float) Units.inchesToMeters(28.0);           // X dimension
    private static final float LENGTH = (float) Units.inchesToMeters(13.5);            // Z dimension
    private static final float FRONT_WALL_HEIGHT = (float) Units.inchesToMeters(14.0);
    private static final float BACK_WALL_HEIGHT = (float) Units.inchesToMeters(15.5);
    private static final float TOP_PLANE_HEIGHT = (float) Units.inchesToMeters(21.375);  // Y height of top edge
    private static final float BACK_WALL_Z = 0.0f;      // Z position of back wall (toward back of robot)
    private static final float WALL_THICKNESS = 0.003f;

    // Fuel game piece properties
    private static final float FUEL_RADIUS = 0.150f / 2f; // meters
    private static final float FUEL_MASS = 0.215f;  // kg 

    // Derived positions
    private static final float FRONT_WALL_Z = BACK_WALL_Z + LENGTH;  // +0.068m (toward front of robot)
    private static final float CENTER_Z = (BACK_WALL_Z + FRONT_WALL_Z) / 2f;
    private static final float FRONT_FLOOR_Y = TOP_PLANE_HEIGHT - FRONT_WALL_HEIGHT;  // 0.159m
    private static final float BACK_FLOOR_Y = TOP_PLANE_HEIGHT - BACK_WALL_HEIGHT;    // 0.270m
    
    // Sensor dimensions - three sensors on the front wall (left, center, right)
    private static final float SENSOR_WIDTH = 0.05f;
    private static final float SENSOR_HEIGHT = 0.05f;  // tall enough to detect fuel
    private static final float SENSOR_DEPTH = 0.01f;   // extends back into hopper to detect contact

    // Floor slope angle (tilted up toward back)
    private static final float FLOOR_SLOPE_ANGLE = (float) Math.atan2(
            BACK_FLOOR_Y - FRONT_FLOOR_Y, LENGTH);

    private final PhysicsSpace physicsSpace;
    private final List<Fuel> fuelBodies = new ArrayList<>();
    private final List<AdjustableHopperComponent> adjustableComponents = new ArrayList<>();

    private final static float POLYCARBONATE_FRICTION = 0.08f;

    private static final int GROUP_GHOST  = 1 << 1; // 0x2
    private static final int GROUP_SPHERE = 1 << 2; // 0x4
    private static final int GROUP_HOPPER = 1 << 3; // 0x8

    private BoundingBox hopperSpillageBoundingBox;
    private final Vector3f hopperBoundingBoxBaseCenter = new Vector3f(0f, TOP_PLANE_HEIGHT, CENTER_Z);
    private final float hopperBoundingBoxXExtent = WIDTH;
    private final float hopperBoundingBoxYExtent = TOP_PLANE_HEIGHT * 2f;
    private final float hopperBoundingBoxZExtent = LENGTH;
    private float lastAppliedAdjustment = 0f;
    private List<Pose3d> hopperFuelPoses = Collections.emptyList();

    // Sensors on the front wall for detecting fuel at each shooter position (FIFO queues)
    private final Map<ShooterPosition, Queue<Fuel>> sensors = new EnumMap<>(ShooterPosition.class);
    private int count = 0;

    private enum TagType {
        SHOOTER,
        FUEL,
        HOPPER
    }

    private record Fuel(PhysicsRigidBody body, int id) {}
    private record Tag(TagType type, Object id) {}
    private enum AdjustmentMode {
        STRETCH_POSITIVE_Z,
        TRANSLATE_POSITIVE_Z
    }

    private static final class AdjustableHopperComponent {

        private final PhysicsRigidBody body;
        private final Vector3f baseCenter;
        private final Vector3f baseHalfExtents;
        private final AdjustmentMode mode;

        private AdjustableHopperComponent(
            PhysicsRigidBody body,
            Vector3f baseCenter,
            Vector3f baseHalfExtents,
            AdjustmentMode mode
        ) {
            this.body = body;
            this.baseCenter = baseCenter;
            this.baseHalfExtents = baseHalfExtents;
            this.mode = mode;
        }

        private void applyAdjustment(float adjustmentMeters) {
            Vector3f adjustedCenter = baseCenter.clone();
            Vector3f adjustedHalfExtents = baseHalfExtents.clone();
            switch (mode) {
                case STRETCH_POSITIVE_Z -> {
                    float halfAdjustment = adjustmentMeters / 2f;
                    adjustedCenter.z += halfAdjustment;
                    adjustedHalfExtents.z += halfAdjustment;
                }
                case TRANSLATE_POSITIVE_Z -> adjustedCenter.z += adjustmentMeters;
            }

            body.setCollisionShape(new BoxCollisionShape(
                adjustedHalfExtents.x,
                adjustedHalfExtents.y,
                adjustedHalfExtents.z));
            body.setPhysicsLocation(adjustedCenter);
            body.activate();
        }
    }

    private final Supplier<Angle> collectorAngleSupplier;

    public HopperGamePieceSimulation(Supplier<Angle> collectorAngleSupplier) {
        super(HopperGamePieceSimulation.class.getSimpleName());

        this.collectorAngleSupplier = collectorAngleSupplier;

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
        hopperSpillageBoundingBox = buildHopperSpillageBoundingBox(0f);

        // create sensors on the front wall for detecting fuel
        for (ShooterPosition position : ShooterPosition.values()) {
            PhysicsRigidBody sensor = createFrontWallSensor(position);
            sensors.put(position, new ArrayDeque<>());
            physicsSpace.addCollisionObject(sensor);
        }

        physicsSpace.addCollisionListener(new PhysicsCollisionListener() {

            @Override
            public void collision(PhysicsCollisionEvent event) {
                PhysicsCollisionObject bodyA = event.getObjectA();
                PhysicsCollisionObject bodyB = event.getObjectB();


                Tag tagA = bodyA.getUserObject() instanceof Tag ? (Tag) bodyA.getUserObject() : null;
                Tag tagB = bodyB.getUserObject() instanceof Tag ? (Tag) bodyB.getUserObject() : null;

                // Skip events that do not involve our tagged objects
                if (tagA == null || tagB == null) {
                    return;
                }

                if (tagA.type() == TagType.SHOOTER && tagB.type() == TagType.FUEL) {
                    ShooterPosition position = (ShooterPosition) tagA.id();
                    Fuel fuel = (Fuel) tagB.id();
                    addSensedFuel(position, fuel);
                    
                } else if (tagB.type() == TagType.SHOOTER && tagA.type() == TagType.FUEL) {
                    ShooterPosition position = (ShooterPosition) tagB.id();
                    Fuel fuel = (Fuel) tagA.id();
                    addSensedFuel(position, fuel);
                }
            }
            
        });
    }

    private void addSensedFuel(ShooterPosition position, Fuel fuel) {
        // Check if this fuel is already queued in any sensor
        for (ShooterPosition pos : ShooterPosition.values()) {
            if (sensors.get(pos).stream().anyMatch(f -> f.id() == fuel.id())) {
                return;
            }
        }

        sensors.get(position).add(fuel);
    }
    /**
     * Creates a ghost object sensor on the front wall for the specified shooter position.
     * The sensor detects when fuel is in contact with it.
     */
    private PhysicsRigidBody createFrontWallSensor(ShooterPosition position) {
        BoxCollisionShape shape = new BoxCollisionShape(
            SENSOR_WIDTH / 2f,
            SENSOR_HEIGHT / 2f,
            SENSOR_DEPTH / 2f
        );

        // Use a static rigid body with contact response disabled so Bullet reports collisions
        PhysicsRigidBody sensor = new PhysicsRigidBody(shape, 0f);
        sensor.setContactResponse(false);
        sensor.setUserObject(new Tag(TagType.SHOOTER, position));
        sensor.setCollisionGroup(GROUP_GHOST);
        sensor.setCollideWithGroups(GROUP_SPHERE);
            
        // Calculate X position based on shooter position
        // Hopper X axis: -X is left (robot +Y), +X is right (robot -Y)
        // Each sensor is centered in its third of the hopper width
        // LEFT sensor: center of left third at -WIDTH/3
        // CENTER sensor: center at 0
        // RIGHT sensor: center of right third at +WIDTH/3
        float xPosition;
        switch (position) {
            case LEFT:
                xPosition = -FUEL_RADIUS * 2f;
                break;
            case CENTER:
                xPosition = 0f;
                break;
            case RIGHT:
                xPosition = FUEL_RADIUS * 2f;
                break;
            default:
                xPosition = 0f;
        }

        sensor.setPhysicsLocation(new Vector3f(
            xPosition,
            FRONT_FLOOR_Y + 0.096f,
            FRONT_WALL_Z - SENSOR_DEPTH
        ));

        return sensor;
    }

    /**
     * Periodically updates the simulation.
     */
    @Override
    public void simulationPeriodic(int subFrame) {

        if (subFrame != 0) {
            return;
        }

        Angle collectorAngle = collectorAngleSupplier.get();
        float pivotAngle = (float) COLLECTOR_MAX_ANGLE.minus(collectorAngle).in(Radians);
        float expansionPosition = calculateExpansionPosition(pivotAngle);
        float adjustment = expansionPosition - EXPANSION_ZERO;

        applyGeometryAdjustment(adjustment);

        // Step the physics simulation (20ms timestep for 50Hz update rate)
        physicsSpace.update(0.02f);
        // Manually stepped space needs explicit event distribution for collision listeners
        physicsSpace.distributeEvents();

        // Get robot pose for coordinate transformation
        Pose3d robotPose3d = new Pose3d(Arena2026Rebuilt.getInstance().getRobotPose());
        
        // Check for fuel that has escaped the hopper bounding box and build poses list
        List<Fuel> escapedFuel = new ArrayList<>();
        List<Pose3d> poses = new ArrayList<>();
        for (Fuel fuel : fuelBodies) {
            Vector3f location = fuel.body().getPhysicsLocation(null);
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
        for (Fuel fuel : escapedFuel) {
            // add back to field
            Arena2026Rebuilt.getInstance().addGamePieceProjectile(convert2FuelOnFly(fuel.body(), robotPose3d));
            // remove from hopper simulation
            removeFuel(fuel);
            
        }
    }

    static Vector3f inchesToMeters(double x, double y, double z) {
        return new Vector3f((float)Units.inchesToMeters(x), (float)Units.inchesToMeters(y), (float)Units.inchesToMeters(z));
    }
    static final Vector3f COLLECTOR_PIVOT = inchesToMeters(0.0, 7.25, 11.937);
    static final Vector3f COLLECTOR_PIN = inchesToMeters(0.0, 11.164, 6.501);
    static final Vector3f EXPANSION_PIN = inchesToMeters(0.0, 9.405, 1.437);
    static final Angle COLLECTOR_MAX_ANGLE = Degrees.of(138.0);
    static final Vector3f COLLECTOR_PIN_OFFSET = COLLECTOR_PIN.subtract(COLLECTOR_PIVOT, new Vector3f());
    static final float LINKAGE_LENGTH_METERS = COLLECTOR_PIN.distance(EXPANSION_PIN);
    static final float LINKAGE_LENGTH_METERS_SQ = LINKAGE_LENGTH_METERS * LINKAGE_LENGTH_METERS;
    
    private static final float EXPANSION_ZERO = calculateExpansionPosition(0f);

    static float calculateExpansionPosition(float collectorAngle) {
        // collectorAngle is measured from the fully retracted orientation (zero aligns
        // with +Z, positive rotates toward +Y)
        float cosAngle = (float) Math.cos(collectorAngle);
        float sinAngle = (float) Math.sin(collectorAngle);

        float rotatedY = COLLECTOR_PIN_OFFSET.y * cosAngle - COLLECTOR_PIN_OFFSET.z * sinAngle;
        float rotatedZ = COLLECTOR_PIN_OFFSET.y * sinAngle + COLLECTOR_PIN_OFFSET.z * cosAngle;

        float collectorPinY = COLLECTOR_PIVOT.y + rotatedY;
        float collectorPinZ = COLLECTOR_PIVOT.z + rotatedZ;

        float deltaY = collectorPinY - EXPANSION_PIN.y;
        float deltaZ = (float) Math.sqrt(Math.max(LINKAGE_LENGTH_METERS_SQ - (deltaY * deltaY), 0f));

        return collectorPinZ - deltaZ - EXPANSION_PIN.z;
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
     * @param adjustmentMeters current extension distance to apply along +Z
     * @return the bounding box for fuel spillage
     */
    private BoundingBox buildHopperSpillageBoundingBox(float adjustmentMeters) {
        Vector3f center = hopperBoundingBoxBaseCenter.clone();
        center.z += adjustmentMeters / 2f;
        return new BoundingBox(
            center, 
            hopperBoundingBoxXExtent, 
            hopperBoundingBoxYExtent, 
            hopperBoundingBoxZExtent + adjustmentMeters);
    }

    private void applyGeometryAdjustment(float requestedAdjustmentMeters) {
        
        if (Math.abs(lastAppliedAdjustment - requestedAdjustmentMeters) < 0.001f) {
            return;
        }

        for (AdjustableHopperComponent component : adjustableComponents) {
            component.applyAdjustment(requestedAdjustmentMeters);
        }

        hopperSpillageBoundingBox = buildHopperSpillageBoundingBox(requestedAdjustmentMeters);
        lastAppliedAdjustment = requestedAdjustmentMeters;
    }
    private void registerAdjustableComponent(
        PhysicsRigidBody body,
        Vector3f baseCenter,
        Vector3f baseHalfExtents,
        AdjustmentMode mode
    ) {
        adjustableComponents.add(
            new AdjustableHopperComponent(body, baseCenter.clone(), baseHalfExtents.clone(), mode));
    }

    /**
     * creates a rigid body for the floor and adds it to the physics space given the defined slope and dimensions
     */
    private PhysicsRigidBody createHopperFloor() {
        
        // Create the box shape for the floor
        Vector3f halfExtents = new Vector3f(
            // width of the hopper
            WIDTH / 2f, 
            // thickness of the material
            WALL_THICKNESS / 2f, 
            // length of the floor adjusted for slope
            LENGTH / (float) Math.cos(FLOOR_SLOPE_ANGLE) / 2f 
        );
        BoxCollisionShape shape = new BoxCollisionShape(
            halfExtents.x,
            halfExtents.y,
            halfExtents.z
        );
        
        // Create the rigid body for the floor (polycarbonate friction)
        PhysicsRigidBody body = new PhysicsRigidBody(shape, 0f);
        body.setFriction(POLYCARBONATE_FRICTION);
        body.setRollingFriction(0.01f);
        body.setRestitution(0.05f);
        body.setUserObject(new Tag(TagType.HOPPER, "Floor"));
        body.setCollisionGroup(GROUP_HOPPER);
        body.setCollideWithGroups(GROUP_SPHERE);

        // Set the position and slope of the floor
        Vector3f center = new Vector3f(
            // center position
            0f, 
            // centered half way between front and back floor
            (FRONT_FLOOR_Y + BACK_FLOOR_Y) / 2f, 
            // centered between front and back walls
            CENTER_Z);
        body.setPhysicsLocation(center.clone());
        body.setPhysicsRotation(new Quaternion().fromAngles(FLOOR_SLOPE_ANGLE, 0f, 0f));

        registerAdjustableComponent(body, center, halfExtents, AdjustmentMode.STRETCH_POSITIVE_Z);
        
        return body;
    }

    private PhysicsRigidBody createHopperFrontWall() {

        // Create the box shape for the front wall
        Vector3f halfExtents = new Vector3f(
            // width of the front wall
            WIDTH / 2f, 
            // height of the front wall
            FRONT_WALL_HEIGHT / 2f, 
            // thickness of the front wall
            WALL_THICKNESS / 2f);
        BoxCollisionShape shape = new BoxCollisionShape(
            halfExtents.x,
            halfExtents.y,
            halfExtents.z);

        // Create the rigid body for the front wall
        PhysicsRigidBody body = new PhysicsRigidBody(shape, 0f);
        body.setFriction(POLYCARBONATE_FRICTION);
        body.setRestitution(0.05f);
        body.setUserObject(new Tag(TagType.HOPPER, "FrontWall"));
        body.setCollisionGroup(GROUP_HOPPER);
        body.setCollideWithGroups(GROUP_SPHERE);

        // Set the position of the front wall
        Vector3f center = new Vector3f(
            // center position
            0f, 
            // centered half way between floor and top of wall
            FRONT_FLOOR_Y + FRONT_WALL_HEIGHT / 2f, 
            // just forward of center of robot
            FRONT_WALL_Z);
        body.setPhysicsLocation(center.clone());

        registerAdjustableComponent(body, center, halfExtents, AdjustmentMode.TRANSLATE_POSITIVE_Z);

        return body;
    }

    private PhysicsRigidBody createHopperBackWall() {
        
        // create the box shape for the back wall
        Vector3f halfExtents = new Vector3f(
            // width of the back wall
            WIDTH / 2f, 
            // height of the back wall
            BACK_WALL_HEIGHT / 2f,
            // thickness of the back wall
            WALL_THICKNESS / 2f);
        BoxCollisionShape shape = new BoxCollisionShape(
            halfExtents.x,
            halfExtents.y,
            halfExtents.z);

        // Create the rigid body for the back wall
        PhysicsRigidBody body = new PhysicsRigidBody(shape, 0f);
        body.setFriction(POLYCARBONATE_FRICTION);
        body.setRestitution(0.05f);
        body.setUserObject(new Tag(TagType.HOPPER, "BackWall"));
        body.setCollisionGroup(GROUP_HOPPER);
        body.setCollideWithGroups(GROUP_SPHERE);

        // Set the position of the back wall
        Vector3f center = new Vector3f(
            // center position
            0f, 
            // centered half way between floor and top of wall
            BACK_FLOOR_Y + BACK_WALL_HEIGHT / 2f,
            // all the way back
            BACK_WALL_Z);
        body.setPhysicsLocation(center.clone());

        return body;
    }

    private PhysicsRigidBody createHopperSideWall(boolean isRightSide) {

        // Create the box shape for the side wall
        Vector3f halfExtents = new Vector3f(
            // thickness of the side wall
            WALL_THICKNESS / 2f, 
            // height of the side wall
            FRONT_WALL_HEIGHT / 2f, 
            // length of the side wall
            LENGTH / 2f);
        BoxCollisionShape shape = new BoxCollisionShape(
            halfExtents.x,
            halfExtents.y,
            halfExtents.z);

        // Create the rigid body for the side wall
        PhysicsRigidBody body = new PhysicsRigidBody(shape, 0f);
        body.setFriction(POLYCARBONATE_FRICTION);
        body.setRestitution(0.05f);
        body.setUserObject(new Tag(TagType.HOPPER, isRightSide ? "RightSideWall" : "LeftSideWall"));
        body.setCollisionGroup(GROUP_HOPPER);
        body.setCollideWithGroups(GROUP_SPHERE);

        // set the position of the side wall
        Vector3f center = new Vector3f(
            // left or right of center
            isRightSide ? WIDTH / 2f : -WIDTH / 2f, 
            // centered half way between floor and top of wall
            FRONT_FLOOR_Y + FRONT_WALL_HEIGHT / 2f,
            // centered between front and back walls
            CENTER_Z);
        body.setPhysicsLocation(center.clone());

        registerAdjustableComponent(body, center, halfExtents, AdjustmentMode.STRETCH_POSITIVE_Z);

        return body;

    }

    /**
     * Adds a fuel game piece to the hopper at the specified location.
     *
     * @param location the starting location for the fuel in hopper coordinates
     * @return the PhysicsRigidBody representing the fuel
     */
    private void addFuel(Vector3f location) {
        SphereCollisionShape shape = new SphereCollisionShape(FUEL_RADIUS);
        PhysicsRigidBody body = new PhysicsRigidBody(shape, FUEL_MASS);
        body.setPhysicsLocation(location);
        Fuel fuel = new Fuel(body, count++);
        body.setUserObject(new Tag(TagType.FUEL, fuel));
        body.setCollisionGroup(GROUP_SPHERE);
        body.setCollideWithGroups(GROUP_GHOST | GROUP_HOPPER | GROUP_SPHERE);
        // Bias fuel to roll and settle instead of sticking
        body.setFriction(0.08f);
        body.setRollingFriction(0.005f);
        body.setRestitution(0.03f);
        body.setDamping(0.05f, 0.1f);
        body.setSleepingThresholds(0.04f, 0.04f);
        Logger.info("Added fuel with ID " + count);
        physicsSpace.addCollisionObject(body);
        fuelBodies.add(fuel);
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
        
        for (Fuel fuel : new ArrayList<>(fuelBodies)) {
            removeFuel(fuel);
        }
        

        // Add 8 new fuel game pieces at precise positions within the hopper
        handFeedFuel(8);
    }

    int lastCount = 0;
    /**
     * Gets the poses of all fuel game pieces in the hopper, transformed to field coordinates.
     *
     * @return immutable list of Pose3d representing each fuel's current position and orientation in field space
     */
    public List<Pose3d> getHopperFuel() {
        int count = fuelBodies.size();
        if (lastCount != count) {
            Logger.info("Fuel count changed: -> " + count);
            lastCount = count;
        }
        
        return hopperFuelPoses;
    }

    /**
     * Attempts to obtain fuel from the specified shooter position.
     * If fuel is in contact with the sensor at that position, it is removed from the hopper.
     *
     * @param position the shooter position to obtain fuel from
     * @return true if fuel was successfully obtained and removed, false if no fuel was detected
     */
    public boolean obtainFuel(ShooterPosition position) {

        Fuel fuel = sensors.get(position).poll();
        if (fuel != null) {
            Logger.info("Obtained fuel from shooter position: " + position + " fuel ID " + fuel.id);
            removeFuel(fuel);
            return true;
        }
        return false;
    }

    public void addFuelFromCollector(float centerOffset) {
        addFuel(new Vector3f(
            // horizontal offset from center (collector funnels down by 75%)
            -centerOffset * 0.75f, 
            // vertical above floor
            0.36f,
            // back from center to avoid sensors
            0.263f));
    }

   
    /**
     * Hand-feeds fuel into the hopper by placing them in precise positions to avoid spillage.
     * Places fuel in a grid pattern: 3 in front row, 3 in back row, then 2 stacked on top.
     *
     * @param count number of fuel to add (up to 8)
     */
    public void handFeedFuel(int count) {
        // Spacing between fuel centers (slightly more than diameter for settling)
        float xSpacing = FUEL_RADIUS * 2.1f;
        float zSpacing = FUEL_RADIUS * 2.1f;

        // Bottom layer positions (6 fuel in 2 rows of 3)
        float[][] bottomPositions = {
            // Front row (3 fuel) - closer to front wall
            {-xSpacing, FRONT_WALL_Z - FUEL_RADIUS - 0.02f},
            {0f, FRONT_WALL_Z - FUEL_RADIUS - 0.02f},
            {xSpacing, FRONT_WALL_Z - FUEL_RADIUS - 0.02f},
            // Back row (3 fuel) - behind front row
            {-xSpacing, FRONT_WALL_Z - FUEL_RADIUS - 0.02f - zSpacing},
            {0f, FRONT_WALL_Z - FUEL_RADIUS - 0.02f - zSpacing},
            {xSpacing, FRONT_WALL_Z - FUEL_RADIUS - 0.02f - zSpacing},
        };

        // Top layer positions (2 fuel nestled between bottom layer)
        float[][] topPositions = {
            {-xSpacing / 2f, FRONT_WALL_Z - FUEL_RADIUS - 0.02f - zSpacing / 2f},
            {xSpacing / 2f, FRONT_WALL_Z - FUEL_RADIUS - 0.02f - zSpacing / 2f},
        };

        // Height for bottom layer (resting on floor)
        float bottomY = FRONT_FLOOR_Y + FUEL_RADIUS + 0.01f;
        // Height for top layer (resting on bottom layer)
        float topY = bottomY + FUEL_RADIUS * 1.7f;

        for (int i = 0; i < count && i < 8; i++) {
            float x, z, y;
            if (i < 6) {
                // Bottom layer
                x = bottomPositions[i][0];
                z = bottomPositions[i][1];
                y = bottomY;
            } else {
                // Top layer
                x = topPositions[i - 6][0];
                z = topPositions[i - 6][1];
                y = topY;
            }

            addFuel(new Vector3f(x, y, z));
        }
    }

    private boolean removeFuel(Fuel fuel) {

        // Remove from all sensor queues that may contain this fuel
        for (ShooterPosition position : ShooterPosition.values()) {
            sensors.get(position).removeIf(f -> f.id() == fuel.id());
        }

        if (physicsSpace.contains(fuel.body)) {
            physicsSpace.removeCollisionObject(fuel.body);
        } else {
            Logger.warn("fuel not in physics space, fuel ID " + fuel.id);
        }
        if (!fuelBodies.remove(fuel)) {
            Logger.warn("fuel not in fuelBodies, fuel ID " + fuel.id);
            return false;
        }
        Logger.info("Removed fuel, fuel ID " + fuel.id);
        return true;
    }

    
}
