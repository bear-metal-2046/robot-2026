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

import java.util.ArrayList;
import java.util.List;

import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.CylinderCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;

import static org.tahomarobotics.robot.sim.FuelSimulationConstants.*;

public class FuelRollerBodies {

    // Roller surface friction (rubber-on-rubber grip)
    private static final float ROLLER_FRICTION = 1.0f;
    private static final float ROLLER_RESTITUTION = 0.1f;

    private record Roller(PhysicsRigidBody body, Vector3f rotation, Vector3f originalPosition) {}
    public record RollerConfig(float radius, float length, Vector3f position, int axis) {}

    private final List<Roller> rollers = new ArrayList<>();
    private final PhysicsSpace physicsSpace;

    public FuelRollerBodies(PhysicsSpace physicsSpace) {
        this.physicsSpace = physicsSpace;
    }

    public void addRoller(RollerConfig config) {
        addRoller(config.radius, config.length, config.position, config.axis, 1f);
    }

    public void addRoller(RollerConfig config, float velScaler) {
        addRoller(config.radius, config.length, config.position, config.axis, velScaler);
    }

    private void addRoller(float radius, float length, Vector3f position, int axis, float velScaler) {

        CylinderCollisionShape shape = new CylinderCollisionShape(radius, length, axis);

        PhysicsRigidBody body = new PhysicsRigidBody(shape, 0f);
        body.setKinematic(true);
        body.setPhysicsLocation(position);

        body.setFriction(ROLLER_FRICTION);
        body.setRestitution(ROLLER_RESTITUTION);

        body.setCollisionGroup(GROUP_STRUCTURE);
        body.setCollideWithGroups(GROUP_SPHERE);

        Vector3f axisVec = switch (axis) {
            case AXIS_X -> new Vector3f(-velScaler, 0, 0); // Negate X axis to match motor direction convention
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
