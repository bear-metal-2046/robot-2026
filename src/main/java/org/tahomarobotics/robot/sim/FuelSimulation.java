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
import com.jme3.bullet.collision.shapes.CylinderCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import com.jme3.system.NativeLibraryLoader;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

/**
 * Simulation of the robot fuel interactions. This uses a different physics engine
 * than the rest of the robot simulation.  Coordinates +Z is forward, +Y is up and +X is right.
 */
public class FuelSimulation extends AbstractSimulation {

    // Load native Bullet physics library before any physics objects are created
    static {
        NativeLibraryLoader.loadNativeLibrary("bulletjme", true);
    }

    // Cylinder axis constants for CylinderCollisionShape
    private static final int AXIS_X = 0;
    private static final int AXIS_Y = 1;
    private static final int AXIS_Z = 2;

    // Roller surface friction (rubber-on-rubber grip)
    private static final float ROLLER_FRICTION = 1.0f;
    private static final float ROLLER_RESTITUTION = 0.1f;
    // Wall surface friction (rubber-on-polycarbonate grip)
    private static final float WALL_FRICTION = 0.08f;
    private static final float WALL_RESTITUTION = 0.1f;

    // Collision groups
    private static final int GROUP_SPHERE = 1 << 2; // 0x4  (fuel)
    private static final int GROUP_STRUCTURE = 1 << 3; // 0x8  (walls, rollers)
    
    private static class WallSet {
        private record Wall(PhysicsRigidBody body, Vector3f originalPosition, Quaternion originalRotation) {}
        private final List<Wall> walls = new ArrayList<>();
        private final PhysicsSpace physicsSpace;

        public WallSet(PhysicsSpace physicsSpace) {
            this.physicsSpace = physicsSpace;
        }

        void addWall(Vector3f size, Vector3f location) {
            addWall(size, location, Vector3f.ZERO);
        }

        void addWall(Vector3f size, Vector3f location, Vector3f rotationEuler) {
            Quaternion rotation = new Quaternion();
            if (!rotationEuler.equals(Vector3f.ZERO)) {
                rotation.fromAngles(rotationEuler.x, rotationEuler.y, rotationEuler.z);
            }
            addWall(size, location, rotation);
        }

        void addCurvedWall(
            Vector3f pivot,
            Vector3f rotationAxis,
            float innerRadius,
            float halfWidth,
            float halfThickness,
            int segmentCount,
            float arcSweepRadians) {

            Vector3f axis = rotationAxis.normalize();
            float radiusToCenter = innerRadius + halfThickness;
            float startAngle = -arcSweepRadians / 2f;
            float step = segmentCount > 1 ? arcSweepRadians / (segmentCount - 1) : arcSweepRadians;

            float halfHeight = radiusToCenter * (float)Math.sin(step / 2d);

            for (int i = 0; i < segmentCount; i++) {
                float angle = startAngle + (step * i);
                Quaternion rotation = new Quaternion().fromAngleAxis(angle, axis);
                Vector3f radial = rotation.mult(new Vector3f(0f, 0f, radiusToCenter));
                Vector3f location = pivot.add(radial);
                addWall(new Vector3f(halfWidth, halfHeight, halfThickness), location, rotation);
            }
        }

        private PhysicsRigidBody createBoxBody(Vector3f halfExtents) {
            BoxCollisionShape shape = new BoxCollisionShape(halfExtents);
            PhysicsRigidBody body = new PhysicsRigidBody(shape, 0f);
            body.setKinematic(true);
            body.setFriction(WALL_FRICTION);
            body.setRestitution(WALL_RESTITUTION);
            body.setCollisionGroup(GROUP_STRUCTURE);
            body.setCollideWithGroups(GROUP_SPHERE);
            physicsSpace.add(body);
            return body;
        }

        private void addWall(Vector3f size, Vector3f location, Quaternion rotation) {
            PhysicsRigidBody body = createBoxBody(size);
            body.setPhysicsRotation(rotation);
            body.setPhysicsLocation(location);
            walls.add(new Wall(body, location.clone(), rotation.clone()));
        }

        public void setLocation(Vector3f translation) {
            for (Wall wall : walls) {
                wall.body().setPhysicsLocation(wall.originalPosition.add(translation));
            }
        }

        public void setRotation(float angle, Vector3f axisPoint, Vector3f rotationAxis) {
            Vector3f normAxis = rotationAxis.normalize();
            Quaternion delta = new Quaternion().fromAngleAxis(angle, normAxis);
            for (Wall wall : walls) {
                Vector3f offset = wall.originalPosition.subtract(axisPoint);
                Vector3f rotatedPos = delta.mult(offset).add(axisPoint);
                Quaternion newRotation = delta.mult(wall.originalRotation);
                wall.body().setPhysicsLocation(rotatedPos);
                wall.body().setPhysicsRotation(newRotation);
            }
        }

    }

    private static class RollerSet {

        private record Roller(PhysicsRigidBody body, Vector3f rotation, Vector3f originalPosition) {}
        private static final List<Roller> rollers = new ArrayList<>();
        private final PhysicsSpace physicsSpace;

        public RollerSet(PhysicsSpace physicsSpace) {
            this.physicsSpace = physicsSpace;
        }

        public void addRoller(float radius, float length, Vector3f position, int axis) {
            addRoller(radius, length, position, axis, 1.0f);
        }
        
        public void addRoller(float radius, float length, Vector3f position, int axis, float velScaler) {
            
            CylinderCollisionShape shape = new CylinderCollisionShape(radius, length, axis);

            PhysicsRigidBody body = new PhysicsRigidBody(shape, 0f);
            body.setKinematic(true);
            body.setPhysicsLocation(position);

            body.setFriction(ROLLER_FRICTION);
            body.setRestitution(ROLLER_RESTITUTION);

            body.setCollisionGroup(GROUP_STRUCTURE);
            body.setCollideWithGroups(GROUP_SPHERE);

            Vector3f axisVec = switch(axis) {
                case AXIS_X -> new Vector3f(velScaler, 0, 0);
                case AXIS_Y -> new Vector3f(0, velScaler, 0);
                case AXIS_Z -> new Vector3f(0, 0, velScaler);
                default -> throw new IllegalArgumentException("Invalid axis: " + axis);
            };

            physicsSpace.add(body);
            Roller roller = new Roller(body, axisVec, new Vector3f(position));
            rollers.add(roller);
        }

        public void setVelocity(float velocity) {
            for (Roller roller : rollers) {
                roller.body.setAngularVelocity(roller.rotation.mult(velocity));
            }
        }

        public void setRotation(float angle, Vector3f axis) {
            Quaternion q = new Quaternion().fromAngleAxis(angle, Vector3f.UNIT_Y);
            for (Roller roller : rollers) {
                Vector3f offset = roller.originalPosition.subtract(axis);
                Vector3f rotated = q.mult(offset);
                roller.body.setPhysicsLocation(axis.add(rotated));
            }
        }

    }

    public static Vector3f inchesToMeters(double x, double y, double z) {
        return new Vector3f((float)Units.inchesToMeters(x), (float)Units.inchesToMeters(y), (float)Units.inchesToMeters(z));
    }


    private static final float COLLECTOR_RADIUS = (float)(Inches.of(1.0).in(Meters));
    private static final float COLLECTOR_SMALLER_RADIUS = (float)(Inches.of(0.625).in(Meters));
    private static final float HOPPER_RADIUS = (float)(Inches.of(0.625).in(Meters));
    private static final float INDEXER_RADIUS = (float)(Inches.of(1.0).in(Meters));
    private static final float INDEXER_SMALLER_RADIUS = (float)(Inches.of(0.825).in(Meters));
    private static final float INDEXER_FLAPPER_RADIUS = (float)(Inches.of(2.5).in(Meters));
    private static final float CORNER_RADIUS = (float)(Inches.of(1.125).in(Meters));
    private static final float SHOOTER_RADIUS = (float)(Inches.of(2.0).in(Meters));
    
    // half lengths for all but shooter and indexer is modeled as one continuous roller
    private static final float COLLECTOR_LENGTH = (float)(Inches.of(22.74474/2d).in(Meters));
    private static final float HOPPER_SHORT_LENGTH = (float)(Inches.of(15.72571/2d).in(Meters));
    private static final float HOPPER_LONG_LENGTH = (float)(Inches.of(26.72571/2d).in(Meters));
    private static final float FLAPPER_LENGTH = (float)(Inches.of(14.88000/2d).in(Meters));
    private static final float INDEXER_LENGTH = (float)(Inches.of(11.78758/2d).in(Meters));
    private static final float CORNER_LENGTH = (float)(Inches.of(2.980/2d).in(Meters));
    private static final float SHOOTER_LENGTH = (float)(Inches.of(11.81250/2d).in(Meters));

    private static final Vector3f SHOOTER_PIVOT = inchesToMeters(0.0, 18.364, -10.465);
    
    private static final double WALL_HALF_THICKNESS = 0.125/2d;
    private static final double WALL_HALF_HEIGHT = 16.0/2d;
    private static final double SIDE_WALL_HALF_LENGTH = 27d/2d;
    private static final double FRONT_WALL_HALF_LENGTH = 27d/2d;
    private static final double TOP_OF_WALLS = 21.375;

    private static final double INDEXER_OUTER_WALL_POSITION_X = 8.000;
    private static final double INDEXER_INNER_WALL_POSITION_X = 1.875;
    private static final double INDEXER_OUTER_WALL_HALF_LENGTH = 8d/2d;
    private static final double INDEXER_OUTER_WALL_POSITION_Z = -3.120 - INDEXER_OUTER_WALL_HALF_LENGTH;
    private static final double INDEXER_INNER_WALL_HALF_LENGTH = 5.685/2d;
    private static final double INDEXER_INNER_WALL_POSITION_Z = -5.435 - INDEXER_INNER_WALL_HALF_LENGTH;
    
    private static final double INDEXER_CENTER_WALL_HALF_LENGTH = 3.570/2d;
    private static final double INDEXER_CENTER_WALL_POSITION_Z = INDEXER_CENTER_WALL_HALF_LENGTH - 2.435;
    private static final double INDEXER_CENTER_WALL_HALF_HEIGHT = 4d/2d;
    private static final double INDEXER_CENTER_WALL_POSITION_Y = 10.186 - INDEXER_CENTER_WALL_HALF_HEIGHT;

    private static final double INDEXER_WEDGE_HALF_LENGTH = 3.0/2d;
    private static final float INDEXER_WEDGE_ROTATION_Y = (float)Degrees.of(31.14).in(Radians);
    private static final double INDEXER_WEDGE_POSITION_X = INDEXER_INNER_WALL_POSITION_X/2d;
    private static final double INDEXER_WEDGE_POSITION_Z = -(2.435 + 5.435)/2d;

    private static final double MOVEABLE_SIDE_WALL_HALF_LENGTH = 19.561/2d;
    private static final double MOVEABLE_FRONT_WALL_HALF_LENGTH = 25.963/2d;
    private static final double MOVEABLE_FRONT_WALL_POSITION_Z = 13.358;
    private static final double MOVEABLE_WALL_HALF_HEIGHT = 12.688/2d;

    private static final float SHOOTER_HOOD_RADIUS = (float)Units.inchesToMeters(7.285);
    private static final float SHOOTER_HOOD_PANEL_HALF_THICKNESS = (float)Units.inchesToMeters(WALL_HALF_THICKNESS);
    private static final int SHOOTER_HOOD_SEGMENTS = 9;
    private static final float SHOOTER_HOOD_ARC_SWEEP = (float)Degrees.of(30).in(Radians);

    private final PhysicsSpace physicsSpace;
    private final RollerSet collectorRollers;
    private final RollerSet hopperRollers;
    private final RollerSet indexerRollers;
    private final RollerSet shooterRollers;
    private final WallSet shooterFixedHood;
    private final WallSet shooterMoveableHood;
    private float shooterHoodAngleRadians = 0f;
    private WallSet hopperWalls;
    private WallSet indexerWalls;
    private WallSet expandingWalls;

    private final Supplier<Angle> collectorPivotPositionSupplier;
    private final Supplier<AngularVelocity> collectorRollerVelocitySupplier;
    private final Supplier<AngularVelocity> hopperRollerVelocitySupplier;
    private final Supplier<AngularVelocity> indexerRollerVelocitySupplier;
    private final Supplier<AngularVelocity> shooterRollerVelocitySupplier;
    private final Supplier<Angle> shooterHoodAngleSupplier;

    public FuelSimulation(
        Supplier<Angle> collectorPivotPositionSupplier,
        Supplier<AngularVelocity> collectorRollerVelocitySupplier,
        Supplier<AngularVelocity> hopperRollerVelocitySupplier,
        Supplier<AngularVelocity> indexerRollerVelocitySupplier,
        Supplier<AngularVelocity> shooterRollerVelocitySupplier,
        Supplier<Angle> shooterHoodAngleSupplier
    ) {
        super(FuelSimulation.class.getSimpleName());

        this.collectorPivotPositionSupplier = collectorPivotPositionSupplier;
        this.collectorRollerVelocitySupplier = collectorRollerVelocitySupplier;
        this.hopperRollerVelocitySupplier = hopperRollerVelocitySupplier;
        this.indexerRollerVelocitySupplier = indexerRollerVelocitySupplier;
        this.shooterRollerVelocitySupplier = shooterRollerVelocitySupplier;
        this.shooterHoodAngleSupplier = shooterHoodAngleSupplier;

        physicsSpace = new PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT);
        physicsSpace.setGravity(new Vector3f(0, -9.81f, 0));

        // ---- collector ----
        collectorRollers = new RollerSet(physicsSpace);
        // top collector roller
        collectorRollers.addRoller(COLLECTOR_RADIUS, COLLECTOR_LENGTH, inchesToMeters(0, 15.815, 4.175), AXIS_X);

        // bottom collector rollers
        collectorRollers.addRoller(COLLECTOR_RADIUS, COLLECTOR_LENGTH, inchesToMeters(0, 15.930, 11.643), AXIS_X, -1.0f);
        collectorRollers.addRoller(COLLECTOR_SMALLER_RADIUS, COLLECTOR_LENGTH, inchesToMeters(0, 10.400, 8.757), AXIS_X, -1.0f);


        // ---- hopper ----
        hopperRollers = new RollerSet(physicsSpace);
        
        // back hopper rollers (
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 4.616, -3.204), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 4.768, -1.756), AXIS_X);

        // middle hopper rollers
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_LONG_LENGTH, inchesToMeters(0, 4.972, 0.202), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_LONG_LENGTH, inchesToMeters(0, 5.175, 2.122), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_LONG_LENGTH, inchesToMeters(0, 5.379, 4.077), AXIS_X);

        // front hopper rollers
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 5.583, 5.996), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 5.735, 7.454), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 5.887, 8.902), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 6.039, 10.350), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, inchesToMeters(0, 6.191, 11.798), AXIS_X);

        // ---- indexer ----
        indexerRollers = new RollerSet(physicsSpace);

        // back indexer rollers
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 4.938, -7.368), AXIS_X);
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 6.565, -9.831), AXIS_X);
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 9.020, -11.470), AXIS_X);
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 11.919, -12.028), AXIS_X);
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 14.973, -11.258), AXIS_X);

        // front indexer rollers
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 11.852, -4.570), AXIS_X, -1.0f);
        indexerRollers.addRoller(INDEXER_SMALLER_RADIUS, INDEXER_LENGTH, inchesToMeters(0, 13.653, -3.783), AXIS_X, -1.0f);

        // front indexer flapper roller
        indexerRollers.addRoller(INDEXER_FLAPPER_RADIUS, FLAPPER_LENGTH, inchesToMeters(0, 13.869, 0.157), AXIS_X, -1.0f);

        // vertical indexer corner rollers
        // left side rollers
        indexerRollers.addRoller(CORNER_RADIUS, CORNER_LENGTH, inchesToMeters(-12.275, 7.3625, -1.2625), AXIS_Y, 1.0f);
        indexerRollers.addRoller(CORNER_RADIUS, CORNER_LENGTH, inchesToMeters(-10.3125, 7.3625, -2.747), AXIS_Y, 1.0f);
        // right side rollers
        indexerRollers.addRoller(CORNER_RADIUS, CORNER_LENGTH, inchesToMeters(10.3125, 7.3625, -2.747), AXIS_Y, -1.0f);
        indexerRollers.addRoller(CORNER_RADIUS, CORNER_LENGTH, inchesToMeters(12.275, 7.3625, -1.2625), AXIS_Y, -1.0f);

        // ---- shooter ----
        shooterRollers = new RollerSet(physicsSpace);
        shooterRollers.addRoller(SHOOTER_RADIUS, SHOOTER_LENGTH, SHOOTER_PIVOT, AXIS_X);


        // Structure walls should have side walls and a moveable front wall attached to inner side walls.  Additinally, the
        // indexer walls should have side walls and two inner walls.  A single wall with wedges take transition it to the inner walls.

        // ---- Stationary hopper walls ----
        hopperWalls = new WallSet(physicsSpace);

        hopperWalls.addWall( // left wall
            inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, SIDE_WALL_HALF_LENGTH), 
            inchesToMeters(-FRONT_WALL_HALF_LENGTH, TOP_OF_WALLS - WALL_HALF_HEIGHT, 0d));
        
        hopperWalls.addWall( // right wall
            inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, SIDE_WALL_HALF_LENGTH), 
            inchesToMeters(FRONT_WALL_HALF_LENGTH, TOP_OF_WALLS - WALL_HALF_HEIGHT, 0d));

        // ---- Stationary indexer walls ----
        indexerWalls = new WallSet(physicsSpace);
        indexerWalls.addWall( // left outer wall
            inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, INDEXER_OUTER_WALL_HALF_LENGTH), 
            inchesToMeters(INDEXER_OUTER_WALL_POSITION_X, TOP_OF_WALLS - WALL_HALF_HEIGHT, INDEXER_OUTER_WALL_POSITION_Z));
        indexerWalls.addWall( // left inner wall
            inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, INDEXER_INNER_WALL_HALF_LENGTH), 
            inchesToMeters(INDEXER_INNER_WALL_POSITION_X, TOP_OF_WALLS - WALL_HALF_HEIGHT, INDEXER_INNER_WALL_POSITION_Z));
        indexerWalls.addWall( // right inner wall
            inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, INDEXER_INNER_WALL_HALF_LENGTH), 
            inchesToMeters(-INDEXER_INNER_WALL_POSITION_X, TOP_OF_WALLS - WALL_HALF_HEIGHT, INDEXER_INNER_WALL_POSITION_Z));
        indexerWalls.addWall( // right outer wall
            inchesToMeters(WALL_HALF_THICKNESS, WALL_HALF_HEIGHT, INDEXER_OUTER_WALL_HALF_LENGTH), 
            inchesToMeters(-INDEXER_OUTER_WALL_POSITION_X, TOP_OF_WALLS - WALL_HALF_HEIGHT, INDEXER_OUTER_WALL_POSITION_Z));
        
        indexerWalls.addWall( // center divider wall
            inchesToMeters(WALL_HALF_THICKNESS, INDEXER_CENTER_WALL_HALF_HEIGHT, INDEXER_CENTER_WALL_HALF_LENGTH), 
            inchesToMeters(0d, INDEXER_CENTER_WALL_POSITION_Y, INDEXER_CENTER_WALL_POSITION_Z));
        indexerWalls.addWall( // left center divider wedge
            inchesToMeters(WALL_HALF_THICKNESS, INDEXER_CENTER_WALL_HALF_HEIGHT, INDEXER_WEDGE_HALF_LENGTH), 
            inchesToMeters(INDEXER_WEDGE_POSITION_X, INDEXER_CENTER_WALL_POSITION_Y, INDEXER_WEDGE_POSITION_Z),
            new Vector3f(0, -INDEXER_WEDGE_ROTATION_Y, 0));
        indexerWalls.addWall( // right center divider wedge
            inchesToMeters(WALL_HALF_THICKNESS, INDEXER_CENTER_WALL_HALF_HEIGHT, INDEXER_WEDGE_HALF_LENGTH), 
            inchesToMeters(-INDEXER_WEDGE_POSITION_X, INDEXER_CENTER_WALL_POSITION_Y, INDEXER_WEDGE_POSITION_Z),
            new Vector3f(0, INDEXER_WEDGE_ROTATION_Y, 0));
        

        // ---- Moveable expanding walls ----
        expandingWalls = new WallSet(physicsSpace);
        expandingWalls.addWall( // front wall
            inchesToMeters(MOVEABLE_FRONT_WALL_HALF_LENGTH, MOVEABLE_WALL_HALF_HEIGHT, WALL_HALF_THICKNESS), 
            inchesToMeters(0, TOP_OF_WALLS - MOVEABLE_WALL_HALF_HEIGHT, MOVEABLE_FRONT_WALL_POSITION_Z));

        expandingWalls.addWall( // left wall
            inchesToMeters(WALL_HALF_THICKNESS, MOVEABLE_WALL_HALF_HEIGHT, MOVEABLE_SIDE_WALL_HALF_LENGTH), 
            inchesToMeters(-MOVEABLE_FRONT_WALL_HALF_LENGTH, TOP_OF_WALLS - MOVEABLE_WALL_HALF_HEIGHT, MOVEABLE_FRONT_WALL_POSITION_Z - MOVEABLE_SIDE_WALL_HALF_LENGTH));
        
        expandingWalls.addWall( // right wall
            inchesToMeters(WALL_HALF_THICKNESS, MOVEABLE_WALL_HALF_HEIGHT, MOVEABLE_SIDE_WALL_HALF_LENGTH), 
            inchesToMeters(MOVEABLE_FRONT_WALL_HALF_LENGTH, TOP_OF_WALLS - MOVEABLE_WALL_HALF_HEIGHT, MOVEABLE_FRONT_WALL_POSITION_Z - MOVEABLE_SIDE_WALL_HALF_LENGTH));

        

        // ---- Fixed Shooter hood (curved wall) ----
        shooterFixedHood = new WallSet(physicsSpace);
        shooterFixedHood.addCurvedWall(
            SHOOTER_PIVOT,
            Vector3f.UNIT_X,
            SHOOTER_HOOD_RADIUS,
            SHOOTER_LENGTH,
            SHOOTER_HOOD_PANEL_HALF_THICKNESS,
            SHOOTER_HOOD_SEGMENTS,
            SHOOTER_HOOD_ARC_SWEEP);
        shooterFixedHood.setRotation(0f, SHOOTER_PIVOT, Vector3f.UNIT_X);

        // ---- Movable Shooter hood (curved wall) ----
        shooterMoveableHood = new WallSet(physicsSpace);
        shooterMoveableHood.addCurvedWall(
            SHOOTER_PIVOT,
            Vector3f.UNIT_X,
            SHOOTER_HOOD_RADIUS,
            SHOOTER_LENGTH,
            SHOOTER_HOOD_PANEL_HALF_THICKNESS,
            SHOOTER_HOOD_SEGMENTS,
            SHOOTER_HOOD_ARC_SWEEP);
        shooterMoveableHood.setRotation(shooterHoodAngleRadians, SHOOTER_PIVOT, Vector3f.UNIT_X);

    }

    private static final Vector3f COLLECTOR_PIVOT = inchesToMeters(0.0, 7.25, 11.937 );
    private static final Vector3f COLLECTOR_PIN = inchesToMeters(0.0, 11.164, 6.501);
    private static final Vector3f EXPANSION_PIN = inchesToMeters(0.0, 9.405, 1.437);
    private static final Angle COLLECTOR_MAX_ANGLE = Degrees.of(138.0);
    private static final Vector3f COLLECTOR_PIN_OFFSET = COLLECTOR_PIN.subtract(COLLECTOR_PIVOT, new Vector3f());
    private static final float LINKAGE_LENGTH_METERS = COLLECTOR_PIN.distance(EXPANSION_PIN);
    private static final float LINKAGE_LENGTH_METERS_SQ = LINKAGE_LENGTH_METERS * LINKAGE_LENGTH_METERS;
    
    
    private float calculateExpansionPosition(float collectorAngle) {
        // collectorAngle is measured from the fully retracted orientation (zero aligns with +Z, positive rotates toward +Y)
        float cosAngle = (float) Math.cos(collectorAngle);
        float sinAngle = (float) Math.sin(collectorAngle);

        float rotatedY = COLLECTOR_PIN_OFFSET.y * cosAngle - COLLECTOR_PIN_OFFSET.z * sinAngle;
        float rotatedZ = COLLECTOR_PIN_OFFSET.y * sinAngle + COLLECTOR_PIN_OFFSET.z * cosAngle;

        float collectorPinY = COLLECTOR_PIVOT.y + rotatedY;
        float collectorPinZ = COLLECTOR_PIVOT.z + rotatedZ;

        float deltaY = collectorPinY - EXPANSION_PIN.y;
        float deltaZ = (float)Math.sqrt(Math.max(LINKAGE_LENGTH_METERS_SQ - (deltaY * deltaY), 0f));

        return collectorPinZ - deltaZ - EXPANSION_PIN.z;
    }


    @Override
    public void simulationPeriodic(int subFrame) {

        // set collecter angle, max angle is postive from zero, so a zero input will move the collector forward the full extent
         float collectorAngle = (float) COLLECTOR_MAX_ANGLE.minus(collectorPivotPositionSupplier.get()).in(Radians);
        collectorRollers.setRotation(collectorAngle, COLLECTOR_PIVOT);

        // set collector speed
        float collectorVelocity = (float)collectorRollerVelocitySupplier.get().in(RadiansPerSecond);
        collectorRollers.setVelocity(collectorVelocity);

        // set hopper speed
        float hopperVelocity = (float)hopperRollerVelocitySupplier.get().in(RadiansPerSecond);
        hopperRollers.setVelocity(hopperVelocity);
        
        // set indexer speed
        float indexerVelocity = (float)indexerRollerVelocitySupplier.get().in(RadiansPerSecond);
        indexerRollers.setVelocity(indexerVelocity);
        
        // set shooter hood angle
        float shooterHoodAngle = (float)shooterHoodAngleSupplier.get().in(Radians);
        shooterMoveableHood.setRotation(shooterHoodAngle, SHOOTER_PIVOT, Vector3f.UNIT_X);

        // set wall position for moveable hopper walls
        float expansionPosition = calculateExpansionPosition(collectorAngle);
        expandingWalls.setLocation(new Vector3f(0, 0, expansionPosition));

        // set shooter speed
        float shooterVelocity = (float)shooterRollerVelocitySupplier.get().in(RadiansPerSecond);
        shooterRollers.setVelocity(shooterVelocity);

        // detect shooter, collector and hopper overflow fuel exits


        physicsSpace.update(0.02f);

    }

    /**
     * This will be used for intaking from the collector and initial loading of fuel.
     * 
     * @param position
     * @param velocity
     */
    public void addFuelBall(Vector3f position, Vector3f velocity) {
        // create a sphere collision shape with radius of a fuel ball
        // create a rigid body with mass and the sphere shape
        // set the initial position and velocity of the rigid body
        // add the rigid body to the physics space with appropriate collision group and mask
    }

    public void setShooterHoodAngleDegrees(double angleDegrees) {
        setShooterHoodAngleRadians((float)Math.toRadians(angleDegrees));
    }

    public void setShooterHoodAngleRadians(float angleRadians) {
        shooterHoodAngleRadians = angleRadians;
        shooterMoveableHood.setRotation(shooterHoodAngleRadians, SHOOTER_PIVOT, Vector3f.UNIT_X);
    }

    public List<Pose3d> getFuelPoses() {
        // iterate through all fuel ball rigid bodies in the physics space
        // for each fuel ball, get its current position and velocity
        // return a list of fuel ball poses (position + velocity)
        return List.of();
    }

    public void intakeFuel(Distance collectorPosition) {

    }
}
