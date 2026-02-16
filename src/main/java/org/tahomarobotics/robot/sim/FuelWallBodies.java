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
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;

import static org.tahomarobotics.robot.sim.FuelSimulationConstants.*;

public class FuelWallBodies {

    // Wall surface friction (rubber-on-polycarbonate grip)
    private static final float WALL_FRICTION = 0.08f;
    private static final float WALL_RESTITUTION = 0.1f;

    private record Wall(PhysicsRigidBody body, Vector3f originalPosition, Quaternion originalRotation) {}
    public record WallConfig(Vector3f size, Vector3f location, Vector3f rotationEuler) {
        public WallConfig(Vector3f size, Vector3f location) {
            this(size, location, Vector3f.ZERO);
        }
    }

    private final List<Wall> walls = new ArrayList<>();
    private final PhysicsSpace physicsSpace;

    public FuelWallBodies(PhysicsSpace physicsSpace) {
        this.physicsSpace = physicsSpace;
    }

    void addWall(WallConfig config) {
        addWall(config.size, config.location);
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

        float halfHeight = radiusToCenter * (float) Math.sin(step / 2d);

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
