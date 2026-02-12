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
import com.jme3.bullet.collision.shapes.CylinderCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import com.jme3.system.NativeLibraryLoader;

import edu.wpi.first.math.util.Units;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;

import java.util.ArrayList;
import java.util.List;

/**
 * Simulation of the robot fuel interactions. This uses a different physics engine
 * than the rest of the robot simulation.  Coordinates +Z is forward, +Y is up and +X is right.
 */
public class FullFuelSimulation extends AbstractSimulation {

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

    // Collision groups
    private static final int GROUP_SPHERE = 1 << 2; // 0x4  (fuel)
    private static final int GROUP_STRUCTURE = 1 << 3; // 0x8  (walls, rollers)

    private final PhysicsSpace physicsSpace;
    private final RollerSet collectorRollers;
    private final RollerSet hopperRollers;
    private final RollerSet indexerRollers;
    private final RollerSet shooterRollers;
    
    private static class RollerSet {

        private record Roller(PhysicsRigidBody body, Vector3f rotation, Vector3f originalPosition) {}
        private static final List<Roller> rollers = new ArrayList<>();
        private final PhysicsSpace physicsSpace;

        public RollerSet(PhysicsSpace physicsSpace) {
            this.physicsSpace = physicsSpace;
        }

        public Roller addRoller(float radius, float length, Vector3f position, int axis) {
            return addRoller(radius, length, position, axis, 1.0f);
        }
        
        public Roller addRoller(float radius, float length, Vector3f position, int axis, float velScaler) {
            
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
            return roller;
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

    public static Vector3f position(double x, double y, double z) {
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

    private static final Vector3f COLLECTOR_PIVOT = position(0.0, 7.25, 11.937 );
    
    public FullFuelSimulation() {
        super(FullFuelSimulation.class.getSimpleName());

        physicsSpace = new PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT);
        physicsSpace.setGravity(new Vector3f(0, -9.81f, 0));

        // ---- collector ----
        collectorRollers = new RollerSet(physicsSpace);
        // top collector roller
        collectorRollers.addRoller(COLLECTOR_RADIUS, COLLECTOR_LENGTH, position(0, 15.815, 4.175), AXIS_X);

        // bottom collector rollers
        collectorRollers.addRoller(COLLECTOR_RADIUS, COLLECTOR_LENGTH, position(0, 15.930, 11.643), AXIS_X, -1.0f);
        collectorRollers.addRoller(COLLECTOR_SMALLER_RADIUS, COLLECTOR_LENGTH, position(0, 10.400, 8.757), AXIS_X, -1.0f);


        // ---- hopper ----
        hopperRollers = new RollerSet(physicsSpace);
        
        // back hopper rollers (
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, position(0, 4.616, -3.204), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, position(0, 4.768, -1.756), AXIS_X);

        // middle hopper rollers
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_LONG_LENGTH, position(0, 4.972, 0.202), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_LONG_LENGTH, position(0, 5.175, 2.122), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_LONG_LENGTH, position(0, 5.379, 4.077), AXIS_X);

        // front hopper rollers
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, position(0, 5.583, 5.996), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, position(0, 5.735, 7.454), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, position(0, 5.887, 8.902), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, position(0, 6.039, 10.350), AXIS_X);
        hopperRollers.addRoller(HOPPER_RADIUS, HOPPER_SHORT_LENGTH, position(0, 6.191, 11.798), AXIS_X);

        // ---- indexer ----
        indexerRollers = new RollerSet(physicsSpace);

        // back indexer rollers
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, position(0, 4.938, -7.368), AXIS_X);
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, position(0, 6.565, -9.831), AXIS_X);
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, position(0, 9.020, -11.470), AXIS_X);
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, position(0, 11.919, -12.028), AXIS_X);
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, position(0, 14.973, -11.258), AXIS_X);

        // front indexer rollers
        indexerRollers.addRoller(INDEXER_RADIUS, INDEXER_LENGTH, position(0, 11.852, -4.570), AXIS_X, -1.0f);
        indexerRollers.addRoller(INDEXER_SMALLER_RADIUS, INDEXER_LENGTH, position(0, 13.653, -3.783), AXIS_X, -1.0f);

        // front indexer flapper roller
        // TODO: need to make it very compliant
        indexerRollers.addRoller(INDEXER_FLAPPER_RADIUS, FLAPPER_LENGTH, position(0, 13.869, 0.157), AXIS_X, -1.0f);

        // vertical indexer corner rollers
        // left side rollers
        indexerRollers.addRoller(CORNER_RADIUS, CORNER_LENGTH, position(-12.275, 7.3625, -1.2625), AXIS_Y, 1.0f);
        indexerRollers.addRoller(CORNER_RADIUS, CORNER_LENGTH, position(-10.3125, 7.3625, -2.747), AXIS_Y, 1.0f);
        // right side rollers
        indexerRollers.addRoller(CORNER_RADIUS, CORNER_LENGTH, position(10.3125, 7.3625, -2.747), AXIS_Y, -1.0f);
        indexerRollers.addRoller(CORNER_RADIUS, CORNER_LENGTH, position(12.275, 7.3625, -1.2625), AXIS_Y, -1.0f);

        // ---- shooter ----
        shooterRollers = new RollerSet(physicsSpace);
        shooterRollers.addRoller(SHOOTER_RADIUS, SHOOTER_LENGTH, position(0, 18.364, -10.465), AXIS_X);


        // Structure walls should have side walls and a moveable front wall attached to inner side walls.  Additinally, the
        // indexer walls should have side walls and two inner walls.  A single wall with wedges take transition it to the inner walls.

        // ---- Stationary side walls ----

        // ---- Moveable front wall attached to inner side walls ----

        // ---- Center wall with transition wedge ----

        // ---- Indexer/Shooter inner and outer walls ----

        // ---- Movable Shooter hood (curved wall) ----

    }

    @Override
    public void simulationPeriodic(int subFrame) {

        // set collecter angle
        collectorRollers.setRotation(0, COLLECTOR_PIVOT);

        // set collector speed
        collectorRollers.setVelocity(0);

        // set hopper speed
        hopperRollers.setVelocity(0);
        // set indexer speed
        indexerRollers.setVelocity(0);
        
        // set shooter hood angle

        // set shooter speed
        shooterRollers.setVelocity(0);

        // detect shooter, collector and hopper overflow fuel exits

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
}
